"""
Logger serial untuk firmware pendulum_ctrl (ESP32 / Arduino Mega)  ->  file CSV.

Pakai (Windows contoh port COM5, Linux/Mac contoh /dev/ttyACM0):
    python log_serial.py PORT NAMA_FILE.csv DURASI_DETIK ["waktu:perintah" ...]

Contoh:
    # hanya merekam data (uji sensor / video open-loop) selama 20 s
    python log_serial.py COM5 data/sensor_test.csv 20

    # uji step: tunggu 5 s (geser cart ke ujung kiri), lalu PWM +90 selama 300 ms
    python log_serial.py COM5 data/step_p90.csv 8 "5:s 90 300"

    # closed loop observer orde minimum, referensi 0.1 m di t = 15 s
    python log_serial.py COM5 data/cl_c3.csv 40 "1:c3" "15:r 0.1" "25:r 0"

Catatan:
- Di awal, board di-reset lalu dikirimi perintah 'z' -> encoder di-nol-kan.
  Pastikan pendulum menggantung diam dan cart di tengah rel saat perintah ini
  dijalankan. Tutup Serial Monitor Arduino IDE dulu (port tidak bisa dipakai berdua).
- Ctrl+C kapan saja: motor dimatikan (perintah 'x') dan file tetap tersimpan.
- Butuh pyserial:  pip install pyserial
"""
import os
import sys
import time

import serial


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(1)
    port, fname, dur = sys.argv[1], sys.argv[2], float(sys.argv[3])
    cmds = []
    for a in sys.argv[4:]:
        t, c = a.split(":", 1)
        cmds.append((float(t), c))
    cmds.sort()

    if os.path.dirname(fname):
        os.makedirs(os.path.dirname(fname), exist_ok=True)
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.05
    ser.dtr = False      # IO0 ESP32 tetap HIGH -> boot normal (bukan mode download)
    ser.rts = False
    ser.open()
    try:
        ser.rts = True   # reset ESP32 lewat pin EN (di Mega tidak berpengaruh)
        time.sleep(0.1)
        ser.rts = False
    except (OSError, serial.SerialException):
        pass             # port tanpa sinyal RTS: lanjut, encoder tetap di-nol-kan lewat 'z'
    print("Port dibuka, menunggu board siap (2.5 s)...")
    time.sleep(2.5)
    ser.write(b"x\nz\n")  # pastikan motor mati, lalu nol-kan encoder
    t0 = time.time()
    n = 0
    buf = b""
    try:
        with open(fname, "w") as f:
            while time.time() - t0 < dur:
                el = time.time() - t0
                while cmds and cmds[0][0] <= el:
                    c = cmds.pop(0)[1]
                    ser.write((c + "\n").encode())
                    print(f"[{el:6.2f} s] kirim: {c}")
                buf += ser.read(ser.in_waiting or 1)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    s = line.decode(errors="ignore").strip()
                    if not s:
                        continue
                    f.write(s + "\n")
                    n += 1
                    if s.startswith("#"):
                        print(f"[{el:6.2f} s] {s}")
                    elif n % 100 == 0:   # tampilkan 1 baris tiap ~1 s
                        print(f"[{el:6.2f} s] {s}")
    except KeyboardInterrupt:
        print("Dihentikan (Ctrl+C).")
    finally:
        try:
            ser.write(b"x\n")
            time.sleep(0.1)
        finally:
            ser.close()
    print(f"Selesai: {n} baris -> {fname}")


if __name__ == "__main__":
    main()
