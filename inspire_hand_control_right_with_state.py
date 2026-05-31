#!/usr/bin/env python3
"""
ROS2 wrapper around the original Inspire Hand RH56 serial reference code.

This version intentionally keeps the reference serial transaction logic simple:
  write request -> sleep(10 ms) -> read_all()
  read request  -> sleep(10 ms) -> read_all() -> decode returned register bytes

Default right-hand topics:
  Subscribe: /teleop/inspire_right_command
  Publish:   /teleop/inspire_right_actual

Both topics use std_msgs/msg/Float32MultiArray with six actuator values.
"""

import threading
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import serial


TOPIC_HAND_RIGHT_COMMAND = '/teleop/inspire_right_command'
TOPIC_HAND_RIGHT_STATE = '/teleop/inspire_right_actual'


# Copied from the provided RH56 reference code.
REGDICT = {
    'ID': 1000,
    'baudrate': 1001,
    'clearErr': 1004,
    'forceClb': 1009,
    'angleSet': 1486,
    'forceSet': 1498,
    'speedSet': 1522,
    'angleAct': 1546,
    'forceAct': 1582,
    'errCode': 1606,
    'statusCode': 1612,
    'temp': 1618,
    'actionSeq': 2320,
    'actionRun': 2322,
}


def openSerial(port: str, baudrate: int) -> serial.Serial:
    """Open the serial port using the same setup as the reference code."""
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baudrate
    ser.open()
    return ser


def writeRegister(
    ser: serial.Serial,
    hand_id: int,
    add: int,
    num: int,
    val: List[int],
    debug_serial: bool = False,
) -> None:
    """Write a register using the original reference-code transaction logic."""
    packet = [0xEB, 0x90]
    packet.append(hand_id)
    packet.append(num + 3)
    packet.append(0x12)
    packet.append(add & 0xFF)
    packet.append((add >> 8) & 0xFF)
    for i in range(num):
        packet.append(val[i])

    checksum = 0x00
    for i in range(2, len(packet)):
        checksum += packet[i]
    checksum &= 0xFF
    packet.append(checksum)

    if debug_serial:
        print('发送到串口的写指令:', [hex(b) for b in packet])

    ser.write(bytes(packet))
    time.sleep(0.01)
    recv = ser.read_all()  # Discard the write response, as in the reference code.
    if debug_serial:
        print('写返回帧:', recv)


def readRegister(
    ser: serial.Serial,
    hand_id: int,
    add: int,
    num: int,
    mute: bool = False,
    debug_serial: bool = False,
) -> List[int]:
    """Read a register using the original reference-code transaction logic."""
    packet = [0xEB, 0x90]
    packet.append(hand_id)
    packet.append(0x04)
    packet.append(0x11)
    packet.append(add & 0xFF)
    packet.append((add >> 8) & 0xFF)
    packet.append(num)

    checksum = 0x00
    for i in range(2, len(packet)):
        checksum += packet[i]
    checksum &= 0xFF
    packet.append(checksum)

    if debug_serial:
        print('发送到串口的读指令:', [hex(b) for b in packet])

    ser.write(bytes(packet))
    time.sleep(0.01)
    recv = ser.read_all()

    if debug_serial:
        print('读返回帧:', recv)

    if len(recv) == 0:
        return []

    # Preserve the reference parser exactly: use LEN at recv[3], then data at recv[7:].
    returned_num = (recv[3] & 0xFF) - 3
    if returned_num <= 0 or len(recv) < 7 + returned_num:
        return []

    values = []
    for i in range(returned_num):
        values.append(recv[7 + i])

    if not mute:
        print('读到的寄存器值依次为:', *values)

    return values


def write6(
    ser: serial.Serial,
    hand_id: int,
    register_name: str,
    values: List[int],
    debug_serial: bool = False,
) -> None:
    """Write six 16-bit actuator values using the reference encoding."""
    if register_name not in ('angleSet', 'forceSet', 'speedSet'):
        raise ValueError("register_name must be 'angleSet', 'forceSet', or 'speedSet'")
    if len(values) != 6:
        raise ValueError('Expected exactly six actuator values')

    encoded = []
    for value in values:
        value = int(value)
        encoded.append(value & 0xFF)
        encoded.append((value >> 8) & 0xFF)

    writeRegister(ser, hand_id, REGDICT[register_name], 12, encoded, debug_serial)


def read6(
    ser: serial.Serial,
    hand_id: int,
    register_name: str,
    debug_serial: bool = False,
) -> Optional[List[int]]:
    """Read and return six decoded values; based directly on the reference read6()."""
    if register_name in ('angleSet', 'forceSet', 'speedSet', 'angleAct', 'forceAct'):
        values = readRegister(
            ser,
            hand_id,
            REGDICT[register_name],
            12,
            mute=True,
            debug_serial=debug_serial,
        )
        if len(values) < 12:
            return None

        decoded = []
        for i in range(6):
            decoded.append((values[2 * i] & 0xFF) + (values[1 + 2 * i] << 8))
        return decoded

    if register_name in ('errCode', 'statusCode', 'temp'):
        values = readRegister(
            ser,
            hand_id,
            REGDICT[register_name],
            6,
            mute=True,
            debug_serial=debug_serial,
        )
        if len(values) < 6:
            return None
        return values[:6]

    raise ValueError(f'Unsupported register: {register_name}')


class InspireRightHandController(Node):
    def __init__(self) -> None:
        super().__init__('inspire_right_hand_controller')

        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('hand_id', 2)
        self.declare_parameter('default_speed', 1000)
        self.declare_parameter('default_force', 500)
        self.declare_parameter('read_rate_hz', 20.0)
        self.declare_parameter('debug_serial', False)
        self.declare_parameter('initialize_hand', True)
        self.declare_parameter('command_topic', TOPIC_HAND_RIGHT_COMMAND)
        self.declare_parameter('state_topic', TOPIC_HAND_RIGHT_STATE)

        self.serial_port = str(self.get_parameter('serial_port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.hand_id = int(self.get_parameter('hand_id').value)
        self.default_speed = int(self.get_parameter('default_speed').value)
        self.default_force = int(self.get_parameter('default_force').value)
        self.read_rate_hz = float(self.get_parameter('read_rate_hz').value)
        self.debug_serial = bool(self.get_parameter('debug_serial').value)
        self.initialize_hand = bool(self.get_parameter('initialize_hand').value)
        self.command_topic = str(self.get_parameter('command_topic').value)
        self.state_topic = str(self.get_parameter('state_topic').value)

        if self.read_rate_hz <= 0.0:
            raise ValueError('read_rate_hz must be positive')

        self.serial_lock = threading.Lock()
        self.failed_read_count = 0

        # Do not continue if the device cannot be opened. Continuing would only
        # generate misleading read-failure warnings.
        self.ser = openSerial(self.serial_port, self.baudrate)
        self.get_logger().info(f'Serial port {self.serial_port} opened successfully')

        if self.initialize_hand:
            with self.serial_lock:
                write6(
                    self.ser,
                    self.hand_id,
                    'speedSet',
                    [self.default_speed] * 6,
                    self.debug_serial,
                )
                time.sleep(0.1)
                write6(
                    self.ser,
                    self.hand_id,
                    'forceSet',
                    [self.default_force] * 6,
                    self.debug_serial,
                )
                time.sleep(0.1)

        self.command_subscription = self.create_subscription(
            Float32MultiArray,
            self.command_topic,
            self.command_callback,
            10,
        )
        self.state_publisher = self.create_publisher(
            Float32MultiArray,
            self.state_topic,
            10,
        )
        self.state_timer = self.create_timer(
            1.0 / self.read_rate_hz,
            self.publish_actual_angles,
        )

        self.get_logger().info('Inspire right hand controller started')
        self.get_logger().info(f'  Hand ID: {self.hand_id}')
        self.get_logger().info(f'  Serial port: {self.serial_port}')
        self.get_logger().info(f'  Subscribing to: {self.command_topic}')
        self.get_logger().info(
            f'  Publishing actual angles to: {self.state_topic} at {self.read_rate_hz:.1f} Hz'
        )

    def command_callback(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 6:
            self.get_logger().warning(f'Expected 6 command values, received {len(msg.data)}')
            return

        angles = []
        for value in msg.data[:6]:
            if value < 0:
                angles.append(-1)
            else:
                angles.append(int(min(max(value, 0.0), 1000.0)))

        try:
            with self.serial_lock:
                write6(self.ser, self.hand_id, 'angleSet', angles, self.debug_serial)
        except serial.SerialException as exc:
            self.get_logger().error(f'Failed to write angleSet: {exc}')

    def publish_actual_angles(self) -> None:
        try:
            with self.serial_lock:
                actual_angles = read6(self.ser, self.hand_id, 'angleAct', self.debug_serial)
        except serial.SerialException as exc:
            self.get_logger().error(f'Failed to read angleAct: {exc}')
            return

        if actual_angles is None:
            self.failed_read_count += 1
            if self.failed_read_count == 1 or self.failed_read_count % 20 == 0:
                self.get_logger().warning(
                    f'No angleAct data received for {self.failed_read_count} consecutive reads. '
                    'Run the standalone reference script with the same serial port and hand ID first.'
                )
            return

        if self.failed_read_count:
            self.get_logger().info('angleAct reads resumed')
            self.failed_read_count = 0

        msg = Float32MultiArray()
        msg.data = [float(value) for value in actual_angles]
        self.state_publisher.publish(msg)

    def destroy_node(self) -> None:
        if hasattr(self, 'ser') and self.ser and self.ser.is_open:
            self.get_logger().info('Closing serial port')
            self.ser.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[InspireRightHandController] = None

    try:
        node = InspireRightHandController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as exc:
        print(f'Failed to start Inspire right hand controller: {exc}')
        print('Check the selected /dev/ttyUSB* port and ensure no other process is using it.')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()