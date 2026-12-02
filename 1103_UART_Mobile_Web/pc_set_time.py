#!/usr/bin/env python3
"""Send local computer time using the course seven-byte UART protocol."""
import argparse
import datetime
import sys
import time

def make_packet(now):
    if not 2000 <= now.year <= 2099:
        raise ValueError('协议仅支持2000年至2099年')
    return bytes((now.year - 2000, now.month, now.day,
                  now.isoweekday(), now.hour, now.minute, now.second))

def main():
    parser = argparse.ArgumentParser(description='STM32七字节串口校时，默认发送一次')
    parser.add_argument('--port', help='Windows示例COM5，macOS示例/dev/cu.usbmodem...')
    parser.add_argument('--list', action='store_true', help='列出串口')
    parser.add_argument('--dry-run', action='store_true', help='只显示数据，不打开串口')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--interval', type=float, default=.2)
    args = parser.parse_args()
    if not 1 <= args.repeat <= 100 or args.interval < .05:
        parser.error('repeat须为1至100，interval须至少0.05秒')
    if args.dry_run:
        print('本机时间:', datetime.datetime.now().isoformat(timespec='seconds'))
        print('HEX:', make_packet(datetime.datetime.now()).hex(' ').upper())
        return 0
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print('请先安装: py -m pip install pyserial', file=sys.stderr)
        return 2
    if args.list:
        for port in list_ports.comports():
            print(port.device, port.description)
        return 0
    if not args.port:
        parser.error('请指定--port，或先执行--list')
    last_ack = None
    try:
        with serial.Serial(args.port, 115200, timeout=1, write_timeout=2) as ser:
            ser.reset_input_buffer()
            for i in range(args.repeat):
                now = datetime.datetime.now()
                packet = make_packet(now)
                ser.write(packet)
                ser.flush()
                ack = ser.read(7)
                if len(ack) != 7:
                    raise RuntimeError(f'只收到{len(ack)}个应答字节，期望7个。检查固件、端口和分组对齐，必要时复位后重试')
                for byte in ack:
                    if last_ack is not None and byte != (last_ack + 1) & 255:
                        raise RuntimeError('应答计数不连续，请确认没有其他发送程序或残留数据')
                    last_ack = byte
                print(f'{i+1}: {now.isoformat(timespec="seconds")}  TX={packet.hex(" ").upper()}  ACK={ack.hex(" ").upper()}')
                if i + 1 < args.repeat:
                    time.sleep(args.interval)
    except (serial.SerialException, OSError, RuntimeError, ValueError) as exc:
        print('校时未完成:', exc, file=sys.stderr)
        return 1
    print('字节应答检查通过。请观察LCD日期时间，确认整组数据已经生效。')
    return 0

if __name__ == '__main__':
    sys.exit(main())
