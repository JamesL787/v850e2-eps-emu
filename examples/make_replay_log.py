"""Write a SYNTHETIC replay log showing the pickle format: list of (t_s, bus, can_addr, data_bytes).
Real logs are not included; this one will not make a real firmware behave. usage: make_replay_log.py out.pkl"""
import pickle, sys, math
fr = []
for k in range(3000):                                   # 30 s at 100 Hz
    t = 1000.0 + k * 0.01
    ang = int(300 * math.sin(k / 80.0))                 # 0.1 deg units
    fr.append((t, 0, 0x156, ang.to_bytes(2, "big", signed=True) + bytes(6)))
    fr.append((t, 0, 0x18F, (0).to_bytes(2, "big", signed=True) + bytes(6)))
pickle.dump(fr, open(sys.argv[1], "wb"))
