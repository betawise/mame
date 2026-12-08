#!/usr/bin/env python3
"""Boot empty AS3000 flash into SmallROM and enumerate/handshake real USB firmware.

Requires original AS3000 3.01 ROMs and a built asma3k; no kernel USB/IP import.
Uses fresh disposable flash/RAM/config; no applet or user session is loaded.
"""
import argparse
import asyncio
import hashlib
import importlib.util
import os
from pathlib import Path
import socket
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument('--rompath', type=Path, required=True, help='directory containing asma3k ROM directory')
ap.add_argument('--executable', type=Path, default=ROOT/'asma3k')
ap.add_argument('--normal', action='store_true', help='check main-ROM HID enumeration instead of SmallROM recovery')
ap.add_argument('--bootstrap', type=Path, help='replay 02/17 30000000/08 with this 1024-byte RAM payload')
args = ap.parse_args()
args.rompath = args.rompath.resolve()
for name, digest in [('smallos3krom.os3kos', '479adbe2f873da053046a749f95d2c86eeada23df442237a613b09e9780fd874'),
                     ('os3krom.os3kos', '732dca63399d883071ce41cc07ad352fa19c506b7b8c307ace16d5c53e6f8708')]:
    assert hashlib.sha256((args.rompath/'asma3k'/name).read_bytes()).hexdigest() == digest, name
spec = importlib.util.spec_from_file_location('usbip', ROOT/'scripts/alphasmart/usbip.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)
with socket.socket() as reserve:
    reserve.bind(('127.0.0.1', 0))
    port = reserve.getsockname()[1]

async def exercise(out):
    async with asyncio.timeout(60):
        while True:
            try:
                reader, writer = await asyncio.open_connection('127.0.0.1', port)
                break
            except ConnectionRefusedError:
                await asyncio.sleep(.05)
        chip = bridge.Chip(reader, writer)
        try:
            while not (out/'ready').exists():
                await asyncio.sleep(.05)
            await chip.request(1 if args.normal else 7)
            state = await chip.state()
            print('After cable attach [VBUS, SoftConnect, endpoints, address]:', list(state), flush=True)
            export = bridge.Export(chip)
            await export.discover()
            product = int.from_bytes(export.device[10:12], 'little')
            if args.normal:
                assert product == 0xbd04, f'main ROM must enumerate HID, got {product:04x}'
                print('PASS main-ROM HID enumeration: 081e:bd04', flush=True)
            else:
                assert product == 0xbd01, f'recovery must be direct USB, got {product:04x}'
                await bridge.probe(export)
                print('PASS SmallROM recovery: direct 081e:bd01 descriptors and Manager 0220 handshake', flush=True)
            if args.bootstrap:
                payload = args.bootstrap.read_bytes()
                assert len(payload) == 0x400
                endpoints = {}
                offset = 0
                while offset < len(export.config):
                    d = export.config[offset:offset+export.config[offset]]
                    if d[1] == 5 and d[3] & 3 == 2:
                        endpoints[bool(d[2] & 0x80)] = d[2] & 15
                    offset += d[0]
                async def send(data):
                    await export.bulk(0, endpoints[False], data, len(data))
                async def receive(expected):
                    reply = await export.bulk(1, endpoints[True], b'', 8)
                    assert len(reply) == 8 and reply[0] == expected, reply.hex()
                    assert sum(reply[:7]) & 255 == reply[7], reply.hex()
                    print('REPLY', reply.hex(), flush=True)
                async def request(code, value=0, extra=0, expected=None):
                    header = bytes([code])+value.to_bytes(4,'big')+extra.to_bytes(2,'big')
                    await send(header+bytes([sum(header)&255]))
                    if expected is not None:
                        await receive(expected)
                await send(b'?\xff\x00reset')
                await send(b'?Swtch\x00\x00')
                assert await export.bulk(1, endpoints[True], b'', 8) == b'Switched'
                await request(2, len(payload), sum(payload)&65535, 0x42)
                await send(payload)
                await receive(0x43)
                await request(0x17, 0x30000000, 1, 0x8c)
                assert (out/'bus-frame.bin').exists(), 'CPU bus-error handler was not entered'
                frame = (out/'bus-frame.bin').read_bytes()
                assert int.from_bytes(frame[2:6], 'big') == 0x30000000, frame.hex()
                print('PASS real bus-error frame:', frame.hex(), flush=True)
                await request(8, expected=0x52)
                while not (out/'result').exists():
                    await asyncio.sleep(.05)
                outcome = (out/'result').read_text().strip()
                assert outcome.startswith('PASS '), outcome
                print(outcome, flush=True)
        finally:
            writer.close()
            await writer.wait_closed()

with tempfile.TemporaryDirectory(prefix='as3000-recovery-') as tmp:
    out = Path(tmp)
    (out/'boot.lua').write_text('local normal_boot='+str(args.normal).lower()+'\nlocal bootstrap_test='+str(bool(args.bootstrap)).lower()+'\n'+Path(__file__).with_suffix('.lua').read_text()+'\n'+(Path(__file__).parent/'bootstrap-monitor.lua').read_text())
    command = [str(args.executable.resolve()), 'asma3k', '-rompath', str(args.rompath),
               '-nvram_directory', str(out/'nvram'), '-cfg_directory', str(out/'cfg'),
               '-video', 'none', '-sound', 'none', '-skip_gameinfo', '-autoboot_delay', '0',
               '-autoboot_script', str(out/'boot.lua'), '-usb', f'socket.127.0.0.1:{port}']
    with (out/'mame.log').open('w') as log:
        process = subprocess.Popen(command, cwd=out, stdout=log, stderr=subprocess.STDOUT,
                                   env={**os.environ, 'SDL_VIDEODRIVER': 'dummy'})
        try:
            asyncio.run(exercise(out))
        except BaseException:
            print((out/'mame.log').read_text(errors='backslashreplace')[-8000:])
            raise
        finally:
            (out/'exit').touch()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
