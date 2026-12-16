#!/usr/bin/env python3
"""Validate dbc/hil_actuator.dbc structure, signal bounds, and E2E CRC-8 consistency."""

from __future__ import annotations

import pathlib
import sys
import cantools


# CRC-8/SAE-J1850 (AUTOSAR E2E Profile 1): poly=0x1D, init=0xFF, xorout=0xFF
def _build_crc8_table() -> list[int]:
    table: list[int] = []
    for i in range(256):
        crc = i
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x1D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
        table.append(crc)
    return table


CRC8_TABLE = _build_crc8_table()


def crc8_sae_j1850_raw(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc = CRC8_TABLE[crc ^ byte]
    return crc ^ 0xFF


def crc8_e2e_frame(can_id: int, payload_first7: bytes) -> int:
    if len(payload_first7) != 7:
        raise ValueError(f"Expected 7 payload bytes before CRC, got {len(payload_first7)}")
    header = bytes((can_id & 0xFF, (can_id >> 8) & 0xFF))
    return crc8_sae_j1850_raw(header + payload_first7)


def main() -> int:
    repo_root = pathlib.Path(__file__).resolve().parent.parent
    dbc_path = repo_root / "dbc" / "hil_actuator.dbc"

    # 1. Standard SAE-J1850 check value verification
    check_val = crc8_sae_j1850_raw(b"123456789")
    assert check_val == 0x4B, f"CRC-8/SAE-J1850 check failed: got 0x{check_val:02X}, expected 0x4B"
    print(f"[PASS] CRC-8/SAE-J1850 check vector ('123456789') = 0x{check_val:02X}")

    # 2. Load DBC with strict cantools parsing
    db = cantools.database.load_file(dbc_path, strict=True)
    print(f"[PASS] Loaded DBC strictly: {dbc_path} ({len(db.messages)} messages)")

    expected_messages = {
        0x100: ("ECU_CTRL_CMD", 8, {"Target_Torque_Nm", "ECU_State", "Fault_Code", "Rolling_Counter", "CRC8"}),
        0x101: ("PLANT_SENSOR_FB", 8, {"Motor_Speed_RadS", "Motor_Pos_Rad", "Load_Torque_Nm", "Rolling_Counter", "Plant_Status", "CRC8"}),
        0x102: ("HIL_SETPOINT_CMD", 8, {"Ref_Speed_RadS", "Enable_Cmd", "Rolling_Counter", "CRC8"}),
    }

    assert len(db.messages) == len(expected_messages), (
        f"Expected {len(expected_messages)} messages, found {len(db.messages)}"
    )

    for can_id, (exp_name, exp_dlc, exp_signals) in expected_messages.items():
        msg = db.get_message_by_frame_id(can_id)
        assert msg.name == exp_name, f"0x{can_id:03X}: expected name {exp_name}, got {msg.name}"
        assert msg.length == exp_dlc, f"0x{can_id:03X}: expected DLC {exp_dlc}, got {msg.length}"
        assert not msg.is_extended_frame, f"0x{can_id:03X}: must be standard 11-bit CAN ID"

        sig_names = {s.name for s in msg.signals}
        assert sig_names == exp_signals, f"0x{can_id:03X}: signal mismatch {sig_names} vs {exp_signals}"

        for sig in msg.signals:
            assert sig.byte_order == "little_endian", (
                f"0x{can_id:03X}.{sig.name}: expected Intel little_endian, got {sig.byte_order}"
            )

        rc_sig = msg.get_signal_by_name("Rolling_Counter")
        crc_sig = msg.get_signal_by_name("CRC8")
        assert (rc_sig.start, rc_sig.length) == (48, 4), f"0x{can_id:03X}: Rolling_Counter must be bit 48|4"
        assert (crc_sig.start, crc_sig.length) == (56, 8), f"0x{can_id:03X}: CRC8 must be bit 56|8"

        print(f"[PASS] 0x{can_id:03X} {msg.name} (DLC={msg.length}, {len(msg.signals)} signals, Intel @1)")

    # 3. Round-trip encode/decode + E2E CRC check for all 3 frames
    test_vectors = [
        (
            0x100,
            {
                "Target_Torque_Nm": 1.250,
                "ECU_State": 1,
                "Fault_Code": 0x05,
                "Rolling_Counter": 7,
                "CRC8": 0,
            },
        ),
        (
            0x101,
            {
                "Motor_Speed_RadS": -123.45,
                "Motor_Pos_Rad": -3.14,
                "Load_Torque_Nm": 0.750,
                "Rolling_Counter": 12,
                "Plant_Status": 0x03,
                "CRC8": 0,
            },
        ),
        (
            0x102,
            {
                "Ref_Speed_RadS": 100.00,
                "Enable_Cmd": 1,
                "Rolling_Counter": 15,
                "CRC8": 0,
            },
        ),
    ]

    for can_id, payload_dict in test_vectors:
        msg = db.get_message_by_frame_id(can_id)
        raw = bytearray(msg.encode(payload_dict, strict=True))
        crc = crc8_e2e_frame(can_id, bytes(raw[:7]))
        raw[7] = crc
        decoded = msg.decode(bytes(raw), decode_choices=False)
        assert decoded["CRC8"] == crc
        assert crc8_e2e_frame(can_id, bytes(raw[:7])) == decoded["CRC8"]
        for key, expected_val in payload_dict.items():
            if key == "CRC8":
                continue
            assert abs(float(decoded[key]) - float(expected_val)) < 1e-6, (
                f"0x{can_id:03X}.{key}: expected {expected_val}, decoded {decoded[key]}"
            )
        print(f"[PASS] Round-trip E2E frame 0x{can_id:03X}: raw={raw.hex(' ').upper()} CRC8=0x{crc:02X}")

    print("\n--- Validating Live Hardware Bench DBC (dbc/hil_dc_motor_bench.dbc) ---")
    bench_dbc_path = repo_root / "dbc" / "hil_dc_motor_bench.dbc"
    bench_db = cantools.database.load_file(bench_dbc_path, strict=True)
    bench_expected = {
        0x100: ("ECU_CTRL_OUT", 8),
        0x200: ("PLANT_MOTOR_FB", 8),
        0x300: ("HOST_SETPOINT_CMD", 8),
    }
    assert len(bench_db.messages) == len(bench_expected)
    for can_id, (exp_name, exp_dlc) in bench_expected.items():
        msg = bench_db.get_message_by_frame_id(can_id)
        assert msg.name == exp_name and msg.length == exp_dlc and not msg.is_extended_frame
        for sig in msg.signals:
            assert sig.byte_order == "little_endian"
        print(f"[PASS] 0x{can_id:03X} {msg.name} (DLC={msg.length}, {len(msg.signals)} signals, Intel @1)")

    # Cross-check bench DBC against exact struct.pack('<hhhBB') layout used on live can0
    import struct
    raw_200 = bench_db.get_message_by_frame_id(0x200).encode(
        {
            "Motor_Speed_RPM": 1000.0,
            "Armature_Current_A": 2.524,
            "Load_Torque_Nm": 0.200,
            "Plant_Alive_Counter": 42,
            "Plant_Status": 1,
        },
        strict=True,
    )
    assert raw_200 == struct.pack("<hhhBB", 10000, 2524, 200, 42, 1), "0x200 struct layout mismatch!"
    print(f"[PASS] Bench 0x200 matches live struct.pack('<hhhBB'): {raw_200.hex(' ').upper()}")

    print("\nAll DBC and E2E contract checks PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
