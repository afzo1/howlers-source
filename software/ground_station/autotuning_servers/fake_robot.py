# Robot simulado: habla el protocolo binario del ESP32-S3 con python_server.py
# (paso 1 de la seccion 11 del README de bench_pid_autotuning). Copiado tal cual
# del Apendice A de firmware/apps/bench_pid_autotuning/README.md.
# Uso: python3 fake_robot.py 5   (con python_server.py corriendo en esta PC)
"""Fake ESP32: speaks the exact firmware protocol against python_server.py."""
import socket, struct, zlib, sys, numpy as np

HOST, PORT = "127.0.0.1", 8888
HDR    = struct.Struct("<BBHI")   # type, version, length, crc32 (8 B)
SAMPLE = struct.Struct("<I15f")   # ts + 3 state + 3 setpoint + 9 errors (64 B)
RESP   = struct.Struct("<9fBB")   # kp[3] ki[3] kd[3] iteration converged (38 B)
DATA, INFER, PIDRESP = 0x01, 0x06, 0x02
BATCH  = 100

def run_samples(n_batches, seed):
    """Synthetic 1 kHz run: setpoint steps, first-order wheel response + noise."""
    rng = np.random.default_rng(seed)
    n = n_batches * BATCH
    sp = np.zeros((n, 3))
    sp[n // 4 : n // 2] = [-12, 12, 0]
    sp[n // 2 : 3 * n // 4] = [12, 12, -12]
    st = np.zeros((n, 3))
    for k in range(1, n):
        st[k] = st[k - 1] + 0.02 * (sp[k] - st[k - 1]) + rng.normal(0, 0.05, 3)
    e = sp - st
    out, ts = [], 1000
    for k in range(n):
        ek1 = e[k - 1] if k > 0 else np.zeros(3)
        ek2 = e[k - 2] if k > 1 else np.zeros(3)
        # Firmware layout: errors[motor][k, k-1, k-2]
        errs = np.stack([e[k], ek1, ek2], axis=1).reshape(-1)
        out.append(SAMPLE.pack(ts + k, *st[k], *sp[k], *errs))
    return out

def send_run(sock, samples, seq0=0):
    for b in range(len(samples) // BATCH):
        chunk = samples[b * BATCH : (b + 1) * BATCH]
        payload = struct.pack("<HH", len(chunk), seq0 + b) + b"".join(chunk)
        crc = zlib.crc32(payload) & 0xFFFFFFFF
        sock.sendall(HDR.pack(DATA, 1, len(payload), crc) + payload)

def request_and_read(sock):
    sock.sendall(HDR.pack(INFER, 1, 0, 0))
    h = b""
    while len(h) < HDR.size:
        h += sock.recv(HDR.size - len(h))
    t, v, ln, crc = HDR.unpack(h)
    p = b""
    while len(p) < ln:
        p += sock.recv(ln - len(p))
    assert t == PIDRESP, f"unexpected type {t}"
    assert ln == RESP.size == 38, f"payload {ln}"
    assert (zlib.crc32(p) & 0xFFFFFFFF) == crc, "crc mismatch"
    f = RESP.unpack(p)
    return dict(kp=f[0:3], ki=f[3:6], kd=f[6:9], iteration=f[9], converged=f[10])

if __name__ == "__main__":
    n_batches = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    s = socket.create_connection((HOST, PORT))
    s.settimeout(120)
    print("sample size:", SAMPLE.size, "bytes; header:", HDR.size, "bytes")
    send_run(s, run_samples(n_batches, 1))
    r1 = request_and_read(s)
    print("RESPONSE 1:", r1)
    send_run(s, run_samples(n_batches, 2))
    r2 = request_and_read(s)
    print("RESPONSE 2:", r2)
    s.close()
