import serial
import socket
import threading
import time
import RPi.GPIO as GPIO
import logging
import configparser
import os
import sys

# ============================================
# CONFIGURATION LOADING
# ============================================

config = configparser.ConfigParser()
config_path = os.path.join(os.path.dirname(__file__), 'config.ini')

if not os.path.exists(config_path):
    print(f"ERROR: config.ini not found at {config_path}")
    sys.exit(1)

config.read(config_path)

# Setup logging
logging.basicConfig(
    level=config.get('logging', 'level', fallback='INFO'),
    format=config.get('logging', 'format', fallback='%(asctime)s - %(name)s - %(levelname)s - %(message)s'),
    handlers=[
        logging.FileHandler('raspberry_pi_control.log'),
        logging.StreamHandler()
    ]
)
logger = logging.getLogger(__name__)
logger.info("System starting...")

# Configuration for server connection
SERVER_IP = config.get('server', 'host', fallback='localhost')
SERVER_PORT = config.getint('server', 'port', fallback=5005)

# Configuration for GPIO pins
COMMAND_PINS = {
    b"FORWARD": config.getint('gpio', 'forward_pin'),
    b"BACKWARD": config.getint('gpio', 'backward_pin'),
    b"START": config.getint('gpio', 'start_pin'),
    b"STOP": config.getint('gpio', 'stop_pin'),
    b"EMERGENCY": config.getint('gpio', 'emergency_pin'),
    b"ARM1_START": config.getint('gpio', 'arm1_start_pin'),
    b"ARM1_STOP": config.getint('gpio', 'arm1_stop_pin'),
    b"ARM2_START": config.getint('gpio', 'arm2_start_pin'),
    b"ARM2_STOP": config.getint('gpio', 'arm2_stop_pin'),
    b"ARM3_START": config.getint('gpio', 'arm3_start_pin'),
    b"ARM3_STOP": config.getint('gpio', 'arm3_stop_pin'),
    b"ARM4_START": config.getint('gpio', 'arm4_start_pin'),
    b"ARM4_STOP": config.getint('gpio', 'arm4_stop_pin'),
}
LIFESIGN_PIN = config.getint('gpio', 'lifesign_pin', fallback=-1)

# Serial Configuration
SERIAL_BAUDRATES = {k: config.getint('serial_baudrate', k, fallback=9600) for k in config['serial_baudrate']} # Device ID focused baud rate
SERIAL_TIMEOUT = config.getint('serial', 'timeout', fallback=1)
TCP_RECV_BUFFER = config.getint('timings', 'tcp_recv_buffer_size', fallback=1024)
TCP_MAX_BUFFER_SIZE = config.getint('timings', 'tcp_max_buffer_size', fallback=10240)
LIFESIGN_INTERVAL = config.getint('timings', 'lifesign_interval', fallback=1)
PING_TIMEOUT = config.getint('timings', 'ping_timeout', fallback=5)
TCP_RECONNECT_INTERVAL = config.getint('timings', 'tcp_reconnect_interval', fallback=5)

# Setup GPIO
GPIO.setmode(GPIO.BCM)
for command_pin in COMMAND_PINS.values():
    GPIO.setup(command_pin, GPIO.OUT, initial=GPIO.LOW)

CONTROL_PINS = set(COMMAND_PINS.values())
if LIFESIGN_PIN >= 0 and LIFESIGN_PIN not in CONTROL_PINS:
    GPIO.setup(LIFESIGN_PIN, GPIO.OUT, initial=GPIO.LOW)
else:
    if LIFESIGN_PIN >= 0:
        logger.warning(f"Lifesign pin {LIFESIGN_PIN} conflicts with a control pin. Lifesign output disabled.")
    LIFESIGN_PIN = None

# Setup Global Situations
is_connected = False
PIN_STATES = {command: False for command in COMMAND_PINS}
gpio_lock = threading.Lock()
last_ping_time = 0

VEHICLE_COMMANDS = {b"START", b"STOP", b"FORWARD", b"BACKWARD"}
ARM_COMMAND_GROUPS = {
    b"ARM1_START": {b"ARM1_START", b"ARM1_STOP"},
    b"ARM1_STOP": {b"ARM1_START", b"ARM1_STOP"},
    b"ARM2_START": {b"ARM2_START", b"ARM2_STOP"},
    b"ARM2_STOP": {b"ARM2_START", b"ARM2_STOP"},
    b"ARM3_START": {b"ARM3_START", b"ARM3_STOP"},
    b"ARM3_STOP": {b"ARM3_START", b"ARM3_STOP"},
    b"ARM4_START": {b"ARM4_START", b"ARM4_STOP"},
    b"ARM4_STOP": {b"ARM4_START", b"ARM4_STOP"},
}

# LIFE SIGN THREAD
def life_sign_thread():
    global last_ping_time, is_connected

    was_backend_alive = False

    while True:
        now = time.monotonic()
        backend_alive = is_connected and (now - last_ping_time) < PING_TIMEOUT
       
        with gpio_lock:
            if backend_alive:
                if LIFESIGN_PIN is not None:
                    GPIO.output(LIFESIGN_PIN, GPIO.HIGH)
            else:
                if LIFESIGN_PIN is not None:
                    GPIO.output(LIFESIGN_PIN, GPIO.LOW)

                # FAIL-SAFE: Heartbeat yokken canlılık dahil tüm çıkışlar LOW.
                reset_command_pins_unlocked()

        if backend_alive and not was_backend_alive:
            logger.info("Heartbeat restored; lifesign is HIGH and control pins remain LOW")
        elif not backend_alive and was_backend_alive:
            logger.warning("Heartbeat lost! System forced to safe state")

        was_backend_alive = backend_alive
        
        time.sleep(LIFESIGN_INTERVAL)

# GPIO CONTROL FUNCTION
def reset_command_pins_unlocked():
    reset_pin_group_unlocked(COMMAND_PINS)

def reset_pin_group_unlocked(commands):
    for command in commands:
        GPIO.output(COMMAND_PINS[command], GPIO.LOW)
        PIN_STATES[command] = False

def reset_all_pins():
    with gpio_lock:
        reset_command_pins_unlocked()
        if LIFESIGN_PIN is not None:
            GPIO.output(LIFESIGN_PIN, GPIO.LOW)
    logger.info("All GPIO pins have been reset")

def set_command_state(command, enabled):
    with gpio_lock:
        if command not in COMMAND_PINS:
            logger.warning(f"Unknown GPIO command: {command}")
            return False

        emergency_active = PIN_STATES[b"EMERGENCY"]
        if emergency_active and command != b"EMERGENCY":
            logger.warning(
                f"Ignored {command.decode(errors='ignore')} because EMERGENCY is active"
            )
            return False

        if command == b"EMERGENCY":
            # Acil durum aracı ve dört kolun tamamını güvenli duruma getirir.
            command_group = set(COMMAND_PINS)
        elif command in VEHICLE_COMMANDS:
            # Ana araç komutları kendi aralarında birbirini dışlar.
            command_group = VEHICLE_COMMANDS
        else:
            # Her kolun START/STOP çifti kendi içinde birbirini dışlar;
            # diğer kollar ve ana araç grubu çalışmaya devam edebilir.
            command_group = ARM_COMMAND_GROUPS[command]

        # LIFESIGN ayrı bir güvenlik çıkışıdır ve burada değiştirilmez.
        reset_pin_group_unlocked(command_group)
        if enabled:
            PIN_STATES[command] = True
            GPIO.output(COMMAND_PINS[command], GPIO.HIGH)

        logger.info(
            f"{command.decode(errors='ignore')} {'ON' if enabled else 'OFF'}; "
            "conflicting pins are LOW"
        )
        return True


# Port numbers of devices
ARDUINO = "arduino"
ESP32 = "esp32"

VALID_COMMANDS = set(COMMAND_PINS)

serial_nodes = {
    device_id: {
        'port': config.get('serial_devices', f'{device_id}_port'),
        'type': config.get('serial_devices', f'{device_id}_type'),
    }
    for device_id in SERIAL_BAUDRATES
}
devices = {node_id: None for node_id in serial_nodes.keys()}

# TCP Connection Management
client = None
tcp_lock = threading.Lock()

def close_tcp_connection(expected_client=None):
    global client, is_connected, last_ping_time

    with tcp_lock:
        if expected_client is not None and client is not expected_client:
            return
        old_client = client
        client = None
        is_connected = False
        last_ping_time = 0
        if old_client is not None:
            try:
                old_client.close()
            except OSError:
                pass

def tcp_connected():
    global client, is_connected
    with tcp_lock:
        if client is not None and is_connected:
            return True
        try:
            client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            client.settimeout(5)  # Add timeout
            client.connect((SERVER_IP, SERVER_PORT))
            client.settimeout(1.0)  # Remove timeout after connection
            is_connected = True
            logger.info(f"Connected to server at {SERVER_IP}:{SERVER_PORT}")
            return True
        except socket.timeout:
            logger.error(f"Connection timeout to {SERVER_IP}:{SERVER_PORT}")
        except (OSError, ConnectionRefusedError) as e:
            logger.error(f"Failed to connect to server: {e}")
        except Exception as e:
            logger.error(f"Unexpected error during connection: {e}")
        finally:
            if not is_connected:
                try:
                    if client:
                        client.close()
                except (OSError, AttributeError):
                    pass
                client = None
                is_connected = False
        return False

# TCP Socket data transmission
def tcp_send_data(data):
    global client, is_connected, last_ping_time
    try:
        if isinstance(data, str):
            data = data.encode()
        
        with tcp_lock:
            if client is None or not is_connected:
                logger.debug("Not connected to server. Cannot send data.")
                is_connected = False
                return False
            try:
                client.sendall(data)
                is_connected = True
                logger.debug(f"Sent data to server")
                return True
            except (BrokenPipeError, ConnectionResetError) as e:
                logger.warning(f"Connection lost while sending: {e}")
                is_connected = False
                last_ping_time = 0
            except OSError as e:
                logger.error(f"Failed to send data: {e}")
                is_connected = False
                last_ping_time = 0
            except Exception as e:
                logger.error(f"Unexpected error sending data: {e}")
            finally:
                if not is_connected:
                    try:
                        if client:
                            client.close()
                    except (OSError, AttributeError):
                        pass
                    client = None
                    is_connected = False
        return False
    except Exception as e:
        logger.error(f"Unexpected error in tcp_send_data: {e}")
        return False

# Try to reconnect to TCP server
def tcp_reconnect():
    global client, is_connected
    while True:
        try:
            if client is None or not is_connected:
                logger.debug("Attempting TCP reconnection...")
                tcp_connected()
            time.sleep(TCP_RECONNECT_INTERVAL)
        except Exception as e:
            logger.error(f"Error in tcp_reconnect: {e}")
            time.sleep(TCP_RECONNECT_INTERVAL)

# Listening to commands 
def command_listener():
    global client, is_connected, last_ping_time
    buffer = b""
    while True:
        current_client = client
        if current_client is None:
            last_ping_time = 0
            buffer = b""
            time.sleep(1)
            continue
        try:
            # Read the command from the socket (Komutu soketten oku)
            try:
                data = current_client.recv(TCP_RECV_BUFFER)
            except socket.timeout:
                continue    
            
            # Append received bytes to buffer; PING is handled when a full line arrives
            if not data:
                close_tcp_connection(current_client)
                buffer = b""
                continue

            buffer += data

            if len(buffer) > TCP_MAX_BUFFER_SIZE:
                logger.error(f"TCP receive buffer exceeded {TCP_MAX_BUFFER_SIZE} bytes; connection closed")
                close_tcp_connection(current_client)
                buffer = b""
                continue

            # Process the buffer until a line arrives (Bir satır gelene kadar tamponu işle)
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                line = line.strip()
                if not line:
                    continue

                logger.debug(f"Received command: {line!r}")

                # Handle simple PING lines which indicate liveness
                if line == b'PING':
                    heartbeat_was_inactive = (
                        not is_connected
                        or (time.monotonic() - last_ping_time) >= PING_TIMEOUT
                    )
                    if heartbeat_was_inactive:
                        # Yeni heartbeat, kesinti öncesindeki kontrol durumlarını geri yüklemez.
                        with gpio_lock:
                            reset_command_pins_unlocked()
                    last_ping_time = time.monotonic()
                    tcp_send_data(b'PONG\n')
                    continue

                if line.startswith(b'CMD|'):
                    parts = line.split(b'|')
                    if len(parts) != 3:
                        logger.warning(f"Malformed command: {line}")
                        continue

                    _, cmd, requested_state = (part.upper() for part in parts)
                    if cmd not in VALID_COMMANDS:
                        logger.warning(f"Unknown command: {cmd}")
                    elif requested_state not in (b"ON", b"OFF"):
                        logger.warning(f"Invalid state for {cmd}: {requested_state}")
                    elif not is_connected or (time.monotonic() - last_ping_time) >= PING_TIMEOUT:
                        logger.warning(f"Ignored {cmd} command because heartbeat is not active")
                    else:
                        try:
                            set_command_state(cmd, requested_state == b"ON")
                        except Exception as e:
                            logger.error(f"Command execution error {cmd}: {e}")
                else:
                    logger.warning(f"Invalid command format: {line}") 



        except Exception as e:
            # Okuma sırasında hata olursa
            logger.error(f"Listen command error: {e}")
            close_tcp_connection(current_client)
            buffer = b""
            time.sleep(1)

# Reading data from serial devices
def serial_reader(port):
    # Belirtilen seri porttan veri oku ve backende gönder
    device_id = port
    while True:
        if devices[device_id] is None:
            try:
                baudrate = SERIAL_BAUDRATES[device_id]
                ser = serial.Serial(serial_nodes[device_id]['port'], baudrate, timeout=SERIAL_TIMEOUT)
                devices[device_id] = ser
                logger.info(f"Connected to {serial_nodes[device_id]['type']} on {serial_nodes[device_id]['port']} at {baudrate} baud")
            except serial.SerialException as e:
                logger.warning(f"Failed to connect to {serial_nodes[device_id]['type']}: {e}")
                time.sleep(2)
                continue
            except Exception as e:
                logger.error(f"Unexpected error opening serial port: {e}")
                time.sleep(2)
                continue
        try:
            line = devices[device_id].readline().decode(errors='ignore').strip()
            if line:
                # Backend formatı: CihazID|Veri\n
                msg = f"{device_id}|{line}\n"

                logger.debug(f"[device {device_id}] -> {line}")
                sent = tcp_send_data(msg)
                if not sent:
                    logger.debug("Reconnecting to TCP server...")
                    time.sleep(0.1)
                   
        except UnicodeDecodeError as e:
            logger.warning(f"Decode error from device {device_id}: {e}")
            continue
        except Exception as e:
            logger.error(f"Error reading from {serial_nodes[device_id]['type']}: {e}")
            try:
                if devices[device_id]:
                    devices[device_id].close()
            except (OSError, AttributeError):
                pass
            devices[device_id] = None
        time.sleep(0.1)   

# MAIN THREADS

if __name__ == "__main__":
    
    logger.info("=" * 60)
    logger.info("Starting Raspberry Pi Control System")
    logger.info("=" * 60)
    
    # Validate configuration
    if not SERVER_IP or SERVER_IP == 'localhost':
        logger.warning(f"SERVER_IP is not properly configured: {SERVER_IP}")
        logger.warning("Update config.ini before deployment")
    
    logger.info(f"Server: {SERVER_IP}:{SERVER_PORT}")
    logger.info(f"Serial baudrates: {SERIAL_BAUDRATES}")
    readable_command_pins = {command.decode(): pin for command, pin in COMMAND_PINS.items()}
    logger.info(f"GPIO command pins: {readable_command_pins}")
    
    # TCP bağlantısını başlat
    tcp_connected()

    # Arka plan iş parçacıklarını başlat
    threading.Thread(target=tcp_reconnect, daemon=True).start()
    threading.Thread(target=command_listener, daemon=True).start()
    threading.Thread(target=life_sign_thread, daemon=True).start()

    # Seri port okuyucuları başlat
    for port in serial_nodes.keys():
        threading.Thread(target=serial_reader, args=(port,), daemon=True).start()

    logger.info("=" * 60)
    logger.info("System is running. Waiting for commands...")
    logger.info("=" * 60)

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        logger.info("Shutdown signal received")
        logger.info("Shutting down system...")
        reset_all_pins()
        try:
            GPIO.cleanup()
            logger.info("GPIO cleanup completed")
        except Exception as e:
            logger.error(f"Error during GPIO cleanup: {e}")
        logger.info("System stopped gracefully")
        sys.exit(0)
