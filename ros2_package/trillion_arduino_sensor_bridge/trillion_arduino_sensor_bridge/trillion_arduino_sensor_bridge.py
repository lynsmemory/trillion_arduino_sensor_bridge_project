#!/usr/bin/env python3

import threading
from typing import List, Optional

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool
from std_msgs.msg import ColorRGBA
from std_msgs.msg import UInt8, UInt16 #홀 센서 (0~1023)를 위해 UInt16 추가

import serial


START_BYTE = 0xAA
END_BYTE_1 = 0xAA
END_BYTE_2 = 0xEE

#프로토콜 상수
PKT_SENSOR_STATE = 0x31
PKT_SET_RGB = 0x42
PKT_PING = 0x7F

MAX_PAYLOAD_LEN = 32


class ParserState:
    WAIT_START_1 = 0
    WAIT_START_2 = 1
    WAIT_START_3 = 2
    READ_PACKET_ID = 3
    READ_LENGTH = 4
    READ_SEQUENCE = 5
    READ_PAYLOAD = 6
    READ_CHECKSUM = 7
    READ_END_1 = 8
    READ_END_2 = 9


class TrillionArduinoSensorBridge(Node):
    def __init__(self):
        super().__init__('trillion_arduino_sensor_bridge')

        self.declare_parameter('port', '/dev/ttyArduino')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('read_period_sec', 0.005)
        self.declare_parameter('ping_period_sec', 1.0)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.read_period_sec = float(self.get_parameter('read_period_sec').value)
        self.ping_period_sec = float(self.get_parameter('ping_period_sec').value)

        self.serial_port: Optional[serial.Serial] = None
        self.serial_lock = threading.Lock()

        self.tx_sequence = 0

        self.parser_state = ParserState.WAIT_START_1
        self.rx_packet_id = 0
        self.rx_length = 0
        self.rx_sequence = 0
        self.rx_payload: List[int] = []
        self.rx_checksum = 0

        # --- Publishers (센서 3종 + RGB 상태) ---
        self.ir_state_pub = self.create_publisher(
            Bool,
            'sensor_bridge/ir_state',
            10
        )

        self.knock_state_pub = self.create_publisher(
            Bool,
            'sensor_bridge/knock_state',
            10
        )

        self.hall_state_pub = self.create_publisher(
            UInt16,
            'sensor_bridge/hall_state',
            10
        )

        self.rgb_state_pub = self.create_publisher(
            ColorRGBA,
            'sensor_bridge/rgb_state',
            10
        )

        self.rx_sequence_pub = self.create_publisher(
            UInt8,
            'sensor_bridge/rx_sequence',
            10
        )

        # ---Subscriptions ---

        self.rgb_cmd_sub = self.create_subscription(
            ColorRGBA,
            'sensor_bridge/rgb_cmd',
            self.rgb_cmd_callback,
            10
        )

        self.open_serial()

        self.read_timer = self.create_timer(
            self.read_period_sec,
            self.read_serial_timer_callback
        )

        self.ping_timer = self.create_timer(
            self.ping_period_sec,
            self.ping_timer_callback
        )

    def open_serial(self):
        try:
            self.serial_port = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.0,
                write_timeout=0.1
            )

            self.serial_port.reset_input_buffer()
            self.serial_port.reset_output_buffer()

            self.get_logger().info(
                f'Opened serial port {self.port} at {self.baudrate} baud.'
            )

        except serial.SerialException as e:
            self.serial_port = None
            self.get_logger().error(
                f'Failed to open serial port {self.port}: {e}'
            )

    def calc_checksum(self,
                      packet_id: int,
                      length: int,
                      sequence: int,
                      payload: List[int]) -> int:
        checksum_sum = 0

        checksum_sum += packet_id
        checksum_sum += length
        checksum_sum += sequence

        for byte_value in payload:
            checksum_sum += byte_value

        return checksum_sum & 0xFF

    def send_packet(self, packet_id: int, payload: List[int]):
        if self.serial_port is None:
            return

        if not self.serial_port.is_open:
            return

        if len(payload) > 255:
            self.get_logger().error('Payload too large.')
            return

        length = len(payload)
        sequence = self.tx_sequence & 0xFF
        checksum = self.calc_checksum(packet_id, length, sequence, payload)

        packet = bytearray()
        packet.append(START_BYTE)
        packet.append(START_BYTE)
        packet.append(START_BYTE)

        packet.append(packet_id & 0xFF)
        packet.append(length & 0xFF)
        packet.append(sequence)

        for byte_value in payload:
            packet.append(byte_value & 0xFF)

        packet.append(checksum)

        packet.append(END_BYTE_1)
        packet.append(END_BYTE_2)

        try:
            with self.serial_lock:
                self.serial_port.write(packet)

            self.tx_sequence = (self.tx_sequence + 1) & 0xFF

        except serial.SerialException as e:
            self.get_logger().warn(f'Serial write failed: {e}')

    def clamp_color_to_u8(self, value: float) -> int:
        if value <= 0.0:
            return 0

        if value >= 1.0:
            return 255

        return int(value * 255.0)

    def rgb_cmd_callback(self, msg: ColorRGBA):
        red = self.clamp_color_to_u8(msg.r)
        green = self.clamp_color_to_u8(msg.g)
        blue = self.clamp_color_to_u8(msg.b)

        self.send_packet(PKT_SET_RGB, [red, green, blue])

    def ping_timer_callback(self):
        self.send_packet(PKT_PING, [])

    def read_serial_timer_callback(self):
        if self.serial_port is None:
            return

        if not self.serial_port.is_open:
            return

        try:
            waiting = self.serial_port.in_waiting

            if waiting <= 0:
                return

            with self.serial_lock:
                data = self.serial_port.read(waiting)

            for byte_value in data:
                self.parse_byte(byte_value)

        except serial.SerialException as e:
            self.get_logger().warn(f'Serial read failed: {e}')

    def reset_parser(self):
        self.parser_state = ParserState.WAIT_START_1
        self.rx_packet_id = 0
        self.rx_length = 0
        self.rx_sequence = 0
        self.rx_payload = []
        self.rx_checksum = 0

    def parse_byte(self, byte_in: int):
        byte_in = byte_in & 0xFF

        if self.parser_state == ParserState.WAIT_START_1:
            if byte_in == START_BYTE:
                self.parser_state = ParserState.WAIT_START_2

        elif self.parser_state == ParserState.WAIT_START_2:
            if byte_in == START_BYTE:
                self.parser_state = ParserState.WAIT_START_3
            else:
                self.parser_state = ParserState.WAIT_START_1

        elif self.parser_state == ParserState.WAIT_START_3:
            if byte_in == START_BYTE:
                self.parser_state = ParserState.READ_PACKET_ID
            else:
                self.parser_state = ParserState.WAIT_START_1

        elif self.parser_state == ParserState.READ_PACKET_ID:
            self.rx_packet_id = byte_in
            self.parser_state = ParserState.READ_LENGTH

        elif self.parser_state == ParserState.READ_LENGTH:
            self.rx_length = byte_in

            if self.rx_length > MAX_PAYLOAD_LEN:
                self.get_logger().warn(
                    f'Invalid payload length: {self.rx_length}'
                )
                self.reset_parser()
                return

            self.rx_payload = []
            self.parser_state = ParserState.READ_SEQUENCE

        elif self.parser_state == ParserState.READ_SEQUENCE:
            self.rx_sequence = byte_in

            if self.rx_length == 0:
                self.parser_state = ParserState.READ_CHECKSUM
            else:
                self.parser_state = ParserState.READ_PAYLOAD

        elif self.parser_state == ParserState.READ_PAYLOAD:
            self.rx_payload.append(byte_in)

            if len(self.rx_payload) >= self.rx_length:
                self.parser_state = ParserState.READ_CHECKSUM

        elif self.parser_state == ParserState.READ_CHECKSUM:
            self.rx_checksum = byte_in
            self.parser_state = ParserState.READ_END_1

        elif self.parser_state == ParserState.READ_END_1:
            if byte_in == END_BYTE_1:
                self.parser_state = ParserState.READ_END_2
            else:
                self.reset_parser()

        elif self.parser_state == ParserState.READ_END_2:
            if byte_in == END_BYTE_2:
                calculated = self.calc_checksum(
                    self.rx_packet_id,
                    self.rx_length,
                    self.rx_sequence,
                    self.rx_payload
                )

                if calculated == self.rx_checksum:
                    self.handle_packet(
                        self.rx_packet_id,
                        self.rx_length,
                        self.rx_sequence,
                        self.rx_payload
                    )
                else:
                    self.get_logger().warn(
                        'Checksum mismatch. '
                        f'packet_id=0x{self.rx_packet_id:02X}, '
                        f'rx=0x{self.rx_checksum:02X}, '
                        f'calc=0x{calculated:02X}'
                    )

            self.reset_parser()

        else:
            self.reset_parser()

    def handle_packet(self,
                      packet_id: int,
                      length: int,
                      sequence: int,
                      payload: List[int]):
        if packet_id == PKT_SENSOR_STATE:
            self.parse_sensor_state(length, sequence, payload)
        else:
            self.get_logger().debug(
                f'Unknown packet id: 0x{packet_id:02X}'
            )

    def parse_sensor_state(self,
                           length: int,
                           sequence: int,
                           payload: List[int]):
        if length != 7:
            self.get_logger().warn(
                f'Invalid sensor state payload length: {length}'
            )
            return

        ir_state = payload[0] != 0
        knock_state = payload[1] != 0

        hall_value = payload[2] | (payload[3] << 8)

        red = payload[4]
        green = payload[5]
        blue = payload[6]

        knock_msg = Bool()
        knock_msg.data = knock_state
        self.knock_state_pub.publish(knock_msg)

        ir_msg = Bool()
        ir_msg.data = ir_state
        self.ir_state_pub.publish(ir_msg)

        hall_msg = UInt16()
        hall_msg.data = hall_value
        self.hall_state_pub.publish(hall_msg)

        rgb_msg = ColorRGBA()
        rgb_msg.r = float(red) / 255.0
        rgb_msg.g = float(green) / 255.0
        rgb_msg.b = float(blue) / 255.0
        rgb_msg.a = 1.0
        self.rgb_state_pub.publish(rgb_msg)

        seq_msg = UInt8()
        seq_msg.data = sequence & 0xFF
        self.rx_sequence_pub.publish(seq_msg)


def main(args=None):
    rclpy.init(args=args)

    node = TrillionArduinoSensorBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.serial_port is not None and node.serial_port.is_open:
            node.serial_port.close()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()