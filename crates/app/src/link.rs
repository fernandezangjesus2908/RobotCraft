//! Enlace TCP bidireccional con microcontroladores.
//!
//! El ESP32 actúa como servidor y la aplicación como cliente. El protocolo es
//! texto UTF-8, una orden por línea:
//!
//! ```text
//! app  -> ESP32 : Q <q1> ... <q6>   ángulos en grados
//!                 PING
//!                 STOP
//! ESP32 -> app  : HELLO ROBOTCRAFT 1 <nombre>
//!                 STATE <q1> ... <q6>  ángulos en grados
//!                 ACK Q
//!                 PONG
//!                 ERR <mensaje>
//! ```
//!
//! La conexión y la lectura se ejecutan en hilos propios para no bloquear la
//! interfaz. La app solo consume eventos ya recibidos.

use std::io::{BufRead, BufReader, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 4210;
pub const PROTOCOL_VERSION: &str = "1";

const CONNECT_TIMEOUT: Duration = Duration::from_secs(4);
const COMMAND_POLL: Duration = Duration::from_millis(80);

#[derive(Clone, Debug, PartialEq)]
pub enum LinkEvent {
    Connected { peer: String },
    Disconnected { reason: String },
    Device { name: String },
    State { q_deg: [f64; 6] },
    Ack { command: String },
    Pong,
    Error { message: String },
}

#[derive(Debug)]
enum Command {
    Pose([f64; 6]),
    Stop,
    Disconnect,
}

#[derive(Debug)]
struct TaggedEvent {
    session: u64,
    event: LinkEvent,
}

pub struct LinkClient {
    commands: Option<Sender<Command>>,
    events: Receiver<TaggedEvent>,
    stop: Option<Arc<AtomicBool>>,
    session: u64,
    next_session: u64,
}

impl Default for LinkClient {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkClient {
    pub fn new() -> Self {
        let (_tx, events) = mpsc::channel();
        Self {
            commands: None,
            events,
            stop: None,
            session: 0,
            next_session: 1,
        }
    }

    /// Abre una conexión en segundo plano. El evento `Connected` o
    /// `Disconnected` llega a través de [`LinkClient::poll`].
    pub fn connect(&mut self, host: &str, port: u16) -> Result<(), String> {
        let host = host.trim();
        if host.is_empty() {
            return Err("Indica la IP o el nombre del ESP32".to_string());
        }
        if port == 0 {
            return Err("El puerto debe estar entre 1 y 65535".to_string());
        }

        self.disconnect();

        let session = self.next_session;
        self.next_session += 1;
        let (command_tx, command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));

        let thread_stop = Arc::clone(&stop);
        let host = host.to_string();
        thread::Builder::new()
            .name("robotcraft-link".to_string())
            .spawn(move || run_session(session, host, port, command_rx, event_tx, thread_stop))
            .map_err(|error| format!("No se pudo crear el hilo de enlace: {error}"))?;

        self.events = event_rx;
        self.commands = Some(command_tx);
        self.stop = Some(stop);
        self.session = session;
        Ok(())
    }

    pub fn disconnect(&mut self) {
        if let Some(commands) = self.commands.take() {
            let _ = commands.send(Command::Disconnect);
        } else if let Some(stop) = self.stop.take() {
            stop.store(true, Ordering::SeqCst);
        }
        self.stop = None;
        self.session = 0;
    }

    pub fn send_pose(&self, q_deg: [f64; 6]) -> bool {
        self.send(Command::Pose(q_deg))
    }

    pub fn stop_motion(&self) -> bool {
        self.send(Command::Stop)
    }

    fn send(&self, command: Command) -> bool {
        self.commands
            .as_ref()
            .map(|sender| sender.send(command).is_ok())
            .unwrap_or(false)
    }

    /// Devuelve los eventos de la sesión actual. Los eventos de conexiones
    /// anteriores se descartan.
    pub fn poll(&mut self) -> Vec<LinkEvent> {
        let mut events = Vec::new();
        while let Ok(tagged) = self.events.try_recv() {
            if tagged.session != self.session {
                continue;
            }
            let disconnected = matches!(tagged.event, LinkEvent::Disconnected { .. });
            events.push(tagged.event);
            if disconnected {
                self.session = 0;
                self.commands = None;
                self.stop = None;
                break;
            }
        }
        events
    }
}

impl Drop for LinkClient {
    fn drop(&mut self) {
        if let Some(commands) = self.commands.take() {
            let _ = commands.send(Command::Disconnect);
        } else if let Some(stop) = self.stop.take() {
            stop.store(true, Ordering::SeqCst);
        }
    }
}

fn run_session(
    session: u64,
    host: String,
    port: u16,
    commands: Receiver<Command>,
    events: Sender<TaggedEvent>,
    stop: Arc<AtomicBool>,
) {
    let address = format!("{host}:{port}");
    let addresses = match address.to_socket_addrs() {
        Ok(addresses) => addresses.collect::<Vec<_>>(),
        Err(error) => {
            send_event(
                &events,
                session,
                LinkEvent::Disconnected {
                    reason: format!("No se pudo resolver {address}: {error}"),
                },
            );
            return;
        }
    };

    if addresses.is_empty() {
        send_event(
            &events,
            session,
            LinkEvent::Disconnected {
                reason: format!("{address} no tiene direcciones"),
            },
        );
        return;
    }

    let mut stream = None;
    let mut last_error = String::new();
    for address in addresses {
        match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(connected) => {
                stream = Some(connected);
                break;
            }
            Err(error) => last_error = format!("{address}: {error}"),
        }
    }

    let Some(mut stream) = stream else {
        send_event(
            &events,
            session,
            LinkEvent::Disconnected {
                reason: format!("No se pudo conectar con {host}:{port} · {last_error}"),
            },
        );
        return;
    };

    let _ = stream.set_nodelay(true);
    let peer = stream
        .peer_addr()
        .map(|address| address.to_string())
        .unwrap_or_else(|_| format!("{host}:{port}"));
    send_event(&events, session, LinkEvent::Connected { peer });

    let reader_stream = match stream.try_clone() {
        Ok(reader_stream) => reader_stream,
        Err(error) => {
            send_event(
                &events,
                session,
                LinkEvent::Disconnected {
                    reason: format!("No se pudo duplicar la conexión: {error}"),
                },
            );
            let _ = stream.shutdown(Shutdown::Both);
            return;
        }
    };

    let reader_stop = Arc::clone(&stop);
    let reader_events = events.clone();
    let reader = thread::Builder::new()
        .name("robotcraft-link-reader".to_string())
        .spawn(move || read_loop(session, reader_stream, reader_events, reader_stop));

    let reader = match reader {
        Ok(reader) => reader,
        Err(error) => {
            send_event(
                &events,
                session,
                LinkEvent::Disconnected {
                    reason: format!("No se pudo iniciar el lector: {error}"),
                },
            );
            let _ = stream.shutdown(Shutdown::Both);
            return;
        }
    };

    let mut disconnect_reason = None;
    while !stop.load(Ordering::SeqCst) {
        match commands.recv_timeout(COMMAND_POLL) {
            Ok(Command::Pose(q)) => {
                if let Err(error) = write_line(&mut stream, &format_pose(&q)) {
                    disconnect_reason = Some(format!("Error al enviar la pose: {error}"));
                    break;
                }
            }
            Ok(Command::Stop) => {
                if let Err(error) = write_line(&mut stream, "STOP") {
                    disconnect_reason = Some(format!("Error al enviar STOP: {error}"));
                    break;
                }
            }
            Ok(Command::Disconnect) => {
                let _ = write_line(&mut stream, "STOP");
                disconnect_reason = Some("Desconectado".to_string());
                break;
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => {
                disconnect_reason = Some("Conexión finalizada".to_string());
                break;
            }
        }
    }

    if let Some(reason) = disconnect_reason {
        if !stop.swap(true, Ordering::SeqCst) {
            send_event(&events, session, LinkEvent::Disconnected { reason });
        }
    }

    let _ = stream.shutdown(Shutdown::Both);
    let _ = reader.join();
}

fn read_loop(session: u64, stream: TcpStream, events: Sender<TaggedEvent>, stop: Arc<AtomicBool>) {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();

    loop {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => {
                if !stop.swap(true, Ordering::SeqCst) {
                    send_event(
                        &events,
                        session,
                        LinkEvent::Disconnected {
                            reason: "La placa cerró la conexión".to_string(),
                        },
                    );
                }
                break;
            }
            Ok(_) => {
                let line = line.trim();
                if line.is_empty() {
                    continue;
                }
                if let Some(event) = parse_event(line) {
                    send_event(&events, session, event);
                }
            }
            Err(error) => {
                if !stop.swap(true, Ordering::SeqCst) {
                    send_event(
                        &events,
                        session,
                        LinkEvent::Disconnected {
                            reason: format!("Error de lectura: {error}"),
                        },
                    );
                }
                break;
            }
        }
    }
}

fn write_line(stream: &mut TcpStream, line: &str) -> std::io::Result<()> {
    stream.write_all(line.as_bytes())?;
    stream.write_all(b"\n")?;
    stream.flush()
}

fn send_event(events: &Sender<TaggedEvent>, session: u64, event: LinkEvent) {
    let _ = events.send(TaggedEvent { session, event });
}

/// Formatea una consigna de seis articulaciones en grados.
pub fn format_pose(q_deg: &[f64; 6]) -> String {
    format!(
        "Q {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}",
        q_deg[0], q_deg[1], q_deg[2], q_deg[3], q_deg[4], q_deg[5]
    )
}

/// Interpreta una línea recibida del microcontrolador.
pub fn parse_event(line: &str) -> Option<LinkEvent> {
    let line = line.trim();

    if let Some(rest) = line.strip_prefix("HELLO ROBOTCRAFT ") {
        let (version, name) = rest.split_once(' ').unwrap_or((rest, ""));
        if version != PROTOCOL_VERSION {
            return Some(LinkEvent::Error {
                message: format!(
                    "El dispositivo usa el protocolo {version}; RobotCraft espera {PROTOCOL_VERSION}"
                ),
            });
        }
        let name = name.trim();
        return Some(LinkEvent::Device {
            name: if name.is_empty() {
                "ESP32".to_string()
            } else {
                name.to_string()
            },
        });
    }

    if let Some(rest) = line.strip_prefix("STATE ") {
        return parse_state(rest).map(|q_deg| LinkEvent::State { q_deg });
    }

    if let Some(rest) = line.strip_prefix("ACK") {
        return Some(LinkEvent::Ack {
            command: rest.trim().to_string(),
        });
    }

    if line == "PONG" {
        return Some(LinkEvent::Pong);
    }

    if let Some(rest) = line.strip_prefix("ERR ") {
        return Some(LinkEvent::Error {
            message: rest.trim().to_string(),
        });
    }

    None
}

fn parse_state(rest: &str) -> Option<[f64; 6]> {
    let mut values = rest.split_whitespace();
    let mut q = [0.0; 6];
    for value in &mut q {
        *value = values.next()?.parse::<f64>().ok()?;
        if !value.is_finite() {
            return None;
        }
    }
    Some(q)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use std::time::Instant;

    #[test]
    fn parses_state_and_device() {
        assert_eq!(
            parse_state("0 45 -120 0 45 0"),
            Some([0.0, 45.0, -120.0, 0.0, 45.0, 0.0])
        );
        assert!(parse_state("0 45 -120 0 45").is_none());
        assert!(parse_state("0 45 nope 0 45 0").is_none());

        assert_eq!(
            parse_event("HELLO ROBOTCRAFT 1 ESP32-S3"),
            Some(LinkEvent::Device {
                name: "ESP32-S3".to_string()
            })
        );
        assert!(matches!(
            parse_event("HELLO ROBOTCRAFT 2 ESP32"),
            Some(LinkEvent::Error { .. })
        ));
        assert_eq!(
            parse_event("STATE 1 2 3 4 5 6"),
            Some(LinkEvent::State {
                q_deg: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
            })
        );
        assert_eq!(parse_event("PONG"), Some(LinkEvent::Pong));
        assert_eq!(
            parse_event("ERR límite alcanzado"),
            Some(LinkEvent::Error {
                message: "límite alcanzado".to_string()
            })
        );
    }

    #[test]
    fn formats_pose_with_three_decimals() {
        let line = format_pose(&[0.0, 45.0, -120.0, 0.0, 45.5, -0.125]);
        assert_eq!(line, "Q 0.000 45.000 -120.000 0.000 45.500 -0.125");
    }

    #[test]
    fn connects_sends_and_receives() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).expect("listener");
        let port = listener.local_addr().expect("dirección").port();

        let server = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            stream
                .set_read_timeout(Some(Duration::from_secs(3)))
                .expect("timeout");
            stream
                .write_all(b"HELLO ROBOTCRAFT 1 Simulador\n")
                .expect("hello");
            let mut reader = BufReader::new(stream.try_clone().expect("clone"));
            let mut line = String::new();
            reader.read_line(&mut line).expect("consigna");
            assert!(line.starts_with("Q "), "consigna inesperada: {line}");
            stream
                .write_all(b"ACK Q\nSTATE 0 45 -120 0 45 0\n")
                .expect("estado");
            let mut extra = String::new();
            let _ = reader.read_line(&mut extra);
        });

        let mut client = LinkClient::new();
        client
            .connect("127.0.0.1", port)
            .expect("conectar al simulador");

        let mut connected = false;
        let mut device = None;
        let mut state = None;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            for event in client.poll() {
                match event {
                    LinkEvent::Connected { .. } => {
                        connected = true;
                        assert!(client.send_pose([0.0, 45.0, -120.0, 0.0, 45.0, 0.0]));
                    }
                    LinkEvent::Device { name } => device = Some(name),
                    LinkEvent::State { q_deg } => state = Some(q_deg),
                    _ => {}
                }
            }
            if state.is_some() {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }

        assert!(connected, "no llegó el evento Connected");
        assert_eq!(device.as_deref(), Some("Simulador"));
        assert_eq!(state, Some([0.0, 45.0, -120.0, 0.0, 45.0, 0.0]));
        client.disconnect();
        let _ = server.join();
    }
}
