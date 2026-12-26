"""RobStride private protocol (CAN 2.0, 29-bit ID, 1 Mbps). RS04 manual 261223, section 4.1 se.
frame ID: bit 28-24 = type, 23-8 = data, 7-0 = motor ID"""
import struct
from params import P

HOST = 0xFD
RANGE = {k: (v["vel_range"], v["peak"]) for k, v in P["motors"].items()}   # speed, torque ka frame scale
PI4 = 12.566370614359172
# kp, kd ka scale motor ke hisaab se ALAG hai (har manual ka section 4.1). Galat scale = motor 10 guna dheela ya sakht
GAIN = {k: (5000., 100.) if k in ("RS03", "RS04", "RS06") else (500., 5.) for k in P["motors"]}
RUN_MODE, LIMIT_TORQUE, CAN_TIMEOUT, ZERO_STA = 0x7005, 0x700B, 0x7028, 0x7029
FAULT = ["undervoltage", "overcurrent", "overtemp", "encoder", "stall/overload", "uncalibrated"]


def _u16(x, lo, hi): return round((min(max(x, lo), hi) - lo) / (hi - lo) * 65535)
def _f(n, lo, hi): return lo + n / 65535 * (hi - lo)
def _id(t, data, mid): return t << 24 | (data & 0xFFFF) << 8 | mid


def control(mid, model, q, dq, kp, kd, tau):
    """type 1: t = kp (q - q_m) + kd (dq - dq_m) + tau, motor ke andar"""
    v, t = RANGE[model]; KP, KD = GAIN[model]; assert kp <= KP and kd <= KD, f"{model}: kp {kp} / kd {kd} had se bahar ({KP}, {KD})"
    return _id(1, _u16(tau, -t, t), mid), struct.pack(">4H", _u16(q, -PI4, PI4), _u16(dq, -v, v), _u16(kp, 0, KP), _u16(kd, 0, KD))


def enable(mid): return _id(3, HOST, mid), bytes(8)
def stop(mid, clear_fault=False): return _id(4, HOST, mid), bytes([1 if clear_fault else 0]) + bytes(7)
def set_zero(mid): return _id(6, HOST, mid), bytes([1]) + bytes(7)


def write(mid, index, value):
    """type 18. float ya int parameter (chhota byte pehle)"""
    return _id(18, HOST, mid), struct.pack("<HH", index, 0) + (struct.pack("<f", value) if isinstance(value, float) else struct.pack("<I", value))


def feedback(cid, data, model):
    """type 2 -> dict. kisi aur type par None"""
    if cid >> 24 & 0x1F != 2: return None
    v, t = RANGE[model]; a, b, c, d = struct.unpack(">4H", data)
    return dict(id=cid >> 8 & 0xFF, q=_f(a, -PI4, PI4), dq=_f(b, -v, v), tau=_f(c, -t, t), temp=d / 10, mode=cid >> 22 & 3, faults=[n for i, n in enumerate(FAULT) if cid >> (16 + i) & 1])


def setup(mid, limit_torque, timeout_s=.05):
    """chalu karne ka kram. CAN toote to timeout_s baad motor khud ruk jaata hai"""
    return [stop(mid, True), write(mid, RUN_MODE, 0), write(mid, LIMIT_TORQUE, float(limit_torque)), write(mid, CAN_TIMEOUT, int(timeout_s * 20000)), enable(mid)]


if __name__ == "__main__":
    i, d = control(10, "RS04", 1.0, 0, 48, 2.24, 5.0); print(f"control ID {i:08X} data {d.hex(' ')}")
    fb = _id(2, 10, HOST) | 2 << 22; r = feedback(fb, struct.pack(">4H", _u16(1.0, -PI4, PI4), _u16(-3, -15, 15), _u16(42, -120, 120), 365), "RS04"); print(r)
    assert abs(r["q"] - 1) < 4e-4 and abs(r["dq"] + 3) < 5e-4 and abs(r["tau"] - 42) < 4e-3 and r["temp"] == 36.5 and r["mode"] == 2 and r["id"] == 10
    for m, (KP, KD) in GAIN.items():                    # har motor ka kp, kd wapas padh kar dekho
        _, d = control(1, m, 0, 0, 40., 2., 0); a = struct.unpack(">4H", d); assert abs(a[2] / 65535 * KP - 40) < .05 and abs(a[3] / 65535 * KD - 2) < 1e-3; print(f"{m}: kp 0-{KP:.0f}, kd 0-{KD:.0f} theek")
