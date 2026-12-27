#!/usr/bin/env python3
# @verifies [SPEC-IR-12] [SPEC-IR-13] [SPEC-IR-36] docs/SPECIFICATION.md
"""ground_link.py <SITL.elf> settings|disconnect|silent_client|simulator_message|flood|endings|twice <tcp base port>
What a ground station can do to the flight program: change a setting, vanish, or stop listening."""
import pathlib, socket, struct, subprocess, sys, tempfile, threading, time

elf, test, port = sys.argv[1], sys.argv[2], int(sys.argv[3])
folder = tempfile.TemporaryDirectory()
BOXNAMES, SETTING, SET_SETTING, SAVE = 116, 0x1003, 0x1004, 250

def start():
    log = open(folder.name + "/log", "a")
    return subprocess.Popen([elf, f"--path={folder.name}/eeprom.bin", f"--tcpbaseport={port}"], stdout=log, stderr=log)

def connect(number=0):
    for _ in range(100):
        try: return socket.create_connection(("127.0.0.1", port + number), 2)
        except OSError: time.sleep(0.1)
    sys.exit("no connection: " + pathlib.Path(folder.name + "/log").read_text()[-300:])

def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c << 1 ^ 0xD5 if c & 0x80 else c << 1) & 0xFF
    return c

def message(command, data=b""):                      # MSP version 2
    body = struct.pack("<BHH", 0, command, len(data)) + data
    return b"$X<" + body + bytes([crc8(body)])

def answer_times(s, seconds):                        # ms, for a second ground station on another port
    times, end = [], time.time() + seconds
    while time.time() < end:
        a = time.perf_counter(); ask(s, 101); times.append((time.perf_counter() - a) * 1000)
        time.sleep(0.005)
    return sorted(times)

def answer(s):                                       # one whole message: it can come in pieces
    got = b""
    while len(got) < 8 or len(got) < 9 + struct.unpack_from("<H", got, 6)[0]:
        part = s.recv(4096)
        if not part: sys.exit("connection closed")
        got += part
    return got

def ask(s, command, data=b""):
    s.sendall(message(command, data))
    got = answer(s)
    if got[:3] != b"$X>": sys.exit(f"command {command:#x} refused: {got[:3]}")
    return got[8:-1]

program = start()
try:
    s = connect()
    if test == "settings":                           # [SPEC-FLIGHT-15] item 5
        name = b"mc_p_pitch\0"
        number = lambda data: int.from_bytes(data, "little")
        data = ask(s, SETTING, name)
        before = number(data)
        ask(s, SET_SETTING, name + (before + 7).to_bytes(len(data), "little"))
        ask(s, SAVE)
        time.sleep(1)
        program.kill(); program.wait(); s.close()
        program = start(); s = connect()
        after = number(ask(s, SETTING, name))
        print(f"mc_p_pitch {before}, set to {before + 7}, after a restart {after}")
        ok = after == before + 7
    elif test == "disconnect":                       # the connection breaks while answers are on their way
        for n in range(60):
            s.sendall(message(BOXNAMES) * 300)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
            s.close()
            time.sleep(0.1)
            if program.poll() is not None: break
            s = connect()
        ok = program.poll() is None
        print(f"{n + 1} broken connections, " + ("still running" if ok else f"the flight program ended with {program.returncode}"))
        ok = ok and len(ask(s, BOXNAMES)) > 10
    elif test == "simulator_message":                # INAV would restart or take the motors away
        replies = []
        for data in (b"\x02\x01", b"\x02\x02"):
            s.sendall(message(0x201F, data))
            replies.append(answer(s)[:3])
        time.sleep(1)
        ok = replies == [b"$X!"] * 2 and program.poll() is None and len(ask(s, BOXNAMES)) > 10
        print(f"answers {replies}, " + ("refused" if ok else "OBEYED"))
    elif test == "flood":                            # clients that send as fast as they can: zeros, questions, half messages
        other = connect(1)
        quiet = answer_times(other, 4)
        stop, ok = threading.Event(), True
        def pour(data):
            while not stop.is_set():
                try:
                    c.settimeout(0.2); c.sendall(data)
                except OSError: pass
        for what, data in (("zeros", bytes(65536)), ("questions", message(BOXNAMES) * 3000), ("half messages", b"$X<\0\x65\0\xff\xff" * 8000)):
            stop.clear(); c = s
            t = threading.Thread(target=pour, args=(data,)); t.start()
            loud = answer_times(other, 5)
            stop.set(); t.join()
            print(f"{what}: {len(loud)} answers on the other port, middle {loud[len(loud) // 2]:.1f} ms, worst {loud[-1]:.1f} ms (quiet: {quiet[len(quiet) // 2]:.1f}, {quiet[-1]:.1f})")
            ok = ok and loud[len(loud) // 2] < quiet[len(quiet) // 2] + 10 and loud[-1] < quiet[-1] + 40
    elif test == "endings":                          # what INAV lets end or hold up the program while disarmed
        pid, ok = program.pid, True
        other = connect(1)
        s.sendall(message(245, b"\xFD\x01")); refused = answer(s)[:3] == b"$X!"
        ok = refused and len(ask(other, BOXNAMES)) > 10
        print(f"passthrough refused: {refused}, the other port still answers: {ok}")
        for what, send in (("reboot to the boot loader", message(68, b"\1")), ("dfu on the console", b"#\r\n")):
            s.sendall(send)
            if send[:1] == b"#": time.sleep(1); s.sendall(b"dfu\r\n")
            time.sleep(3)
            alive = program.poll() is None
            if alive: s.close(); other.close(); s = connect(); other = connect(1); alive = len(ask(s, BOXNAMES)) > 10
            print(f"{what}: " + ("started again and answers" if alive else f"ENDED with {program.returncode}"))
            ok = ok and alive
    elif test == "twice":                            # the program is started again while it runs
        second = subprocess.run([elf, f"--path={folder.name}/eeprom.bin", f"--tcpbaseport={port}"], capture_output=True, text=True, timeout=20)
        ok = second.returncode == 1 and "running already" in second.stdout + second.stderr and len(ask(s, BOXNAMES)) > 10
        print(f"the second one ended with {second.returncode}; the first one still answers: {ok}")
    else:                                            # a client that asks and never reads
        s.settimeout(0.05)
        end = time.time() + 15
        while time.time() < end:
            try: s.send(message(BOXNAMES) * 50)
            except OSError: pass
            time.sleep(0.005)
        stat = lambda: sum(map(int, open(f"/proc/{program.pid}/stat").read().rsplit(")", 1)[1].split()[11:13]))
        a = stat(); time.sleep(2); used = stat() - a
        print(f"client silent for 15 s: the program used {used} clock ticks in 2 s")
        ok = program.poll() is None and used > 0
finally:
    program.kill(); program.wait()
sys.exit(0 if ok else 1)
