"""Check the Grey speaker's dewhitened channel 37 frames from btle_rx -s."""
import sys

AD = bytes.fromhex("02 01 02 11 09") + b"Grey Lab Speaker"


def advertising_crc(pdu):
    """BLE CRC-24 in capture order, with reflected advertising seed 0x555555."""
    crc = 0xAAAAAA
    for byte in pdu:
        for i in range(8):
            feedback = (crc ^ (byte >> i)) & 1
            crc = (crc >> 1) ^ (0xDA6000 if feedback else 0)
    return crc.to_bytes(3, "little")


def check_frame(frame, expected_ad=AD):
    """Input starts at the access address and ends with the received CRC."""
    if len(frame) < 15 or frame[:4] != bytes.fromhex("d6 be 89 8e"):
        raise ValueError("Missing advertising access address or truncated frame")
    pdu = frame[4:-3]
    if pdu[0] != 2 or pdu[1] != len(pdu)-2:
        raise ValueError("Unexpected Grey PDU header or length")
    if advertising_crc(pdu) != frame[-3:]:
        raise ValueError("CRC mismatch")
    if pdu[8:] != expected_ad:
        raise ValueError("Advertising data differs from application input")
    return pdu[8:]


def inspect(path):
    count = 0
    with open(path, "rb") as f:
        header = f.read(24)
        if len(header) != 24 or header[:4] != bytes.fromhex("a1 b2 c3 d4") or int.from_bytes(header[20:], "big") != 256:
            raise ValueError("Expected big-endian btle_rx PCAP with LE RF pseudo-header")
        while record := f.read(16):
            if len(record) != 16:
                raise ValueError("Truncated record")
            size = int.from_bytes(record[8:12], "big")
            if not 25 <= size <= 1500:
                raise ValueError("Invalid record size")
            data = f.read(size)
            if len(data) != size or data[0] != 0 or not data[8] & 1:
                raise ValueError("Expected complete dewhitened packet at 2402 MHz")
            frame = data[10:]
            received = check_frame(frame)
            if not count:
                print("Application", AD.hex(" "))
                print("HackRF     ", frame.hex(" "))
                print("Decoded AD ", received.hex(" "))
                print("CRC        ", advertising_crc(frame[4:-3]).hex(" "))
            count += 1
    if not count:
        raise ValueError("No packets")
    print(count, "frames verified")


if __name__ == "__main__":
    inspect(sys.argv[1])
