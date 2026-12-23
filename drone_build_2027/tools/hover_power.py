import sys, glob, os, statistics as st
from pymavlink import DFReader

folder = sys.argv[1]
want = {'BATT_CAPACITY','MOT_THST_HOVER','MOT_SPIN_MIN','MOT_SPIN_ARM','BATT_MONITOR','BATT_AMP_PERVLT','BATT_VOLT_MULT','BATT_LOW_VOLT','FRAME_CLASS','FRAME_TYPE','MOT_PWM_MIN','MOT_PWM_MAX','BATT_ARM_VOLT','BATT_CRT_VOLT'}
for path in sorted(glob.glob(os.path.join(folder, '*.BIN'))):
    r = DFReader.DFReader_binary(path)
    parms = {}
    bat = []   # (t, volt, curr, currtot)
    rcou = []  # (t, max pwm)
    ctun = []  # (t, ThO, Alt)
    types = {}
    while (m := r.recv_msg()) is not None:
        t = m.get_type(); types[t] = types.get(t, 0) + 1
        if t == 'PARM' and m.Name in want: parms[m.Name] = m.Value
        elif t == 'BAT':
            inst = getattr(m, 'Instance', getattr(m, 'Inst', 0))
            if inst == 0: bat.append((m.TimeUS/1e6, m.Volt, m.Curr, getattr(m,'CurrTot',float('nan'))))
        elif t == 'RCOU': rcou.append((m.TimeUS/1e6, max(m.C1, m.C2, m.C3, m.C4)))
        elif t == 'CTUN': ctun.append((m.TimeUS/1e6, getattr(m,'ThO',float('nan')), getattr(m,'Alt',float('nan'))))
    print('=' * 70); print(os.path.basename(path), 'BAT msgs', len(bat), 'RCOU', len(rcou), 'CTUN', len(ctun))
    print('PARM', {k: parms[k] for k in sorted(parms)})
    # flight segments from RCOU > 1150
    segs = []; on = None
    for t, p in rcou:
        if p > 1150 and on is None: on = t
        elif p <= 1150 and on is not None:
            if t - on > 10: segs.append((on, t))
            on = None
    if on is not None and rcou[-1][0] - on > 10: segs.append((on, rcou[-1][0]))
    for a, b in segs:
        # skip first/last 8 s (takeoff/landing)
        bb = [x for x in bat if a + 8 <= x[0] <= b - 5]
        cc = [x for x in ctun if a + 8 <= x[0] <= b - 5]
        if not bb: print(f'  flight {a:.0f}-{b:.0f}s ({b-a:.0f}s): no BAT'); continue
        volts = [x[1] for x in bb]; currs = [x[2] for x in bb]
        tho = [x[1] for x in cc if x[1] == x[1]]
        alt = [x[2] for x in cc if x[2] == x[2]]
        mah = (bb[-1][3] - bb[0][3]) if bb[0][3] == bb[0][3] else float('nan')
        print(f'  flight {a:.0f}-{b:.0f}s ({b-a:.0f}s): V {st.mean(volts):.2f} ({min(volts):.2f}-{max(volts):.2f})  I {st.mean(currs):.2f} A (med {st.median(currs):.2f}, {min(currs):.2f}-{max(currs):.2f})  P {st.mean(v*i for v,i in zip(volts,currs)):.1f} W  used {mah:.0f} mAh  ThO {st.mean(tho) if tho else float("nan"):.3f}  alt {st.mean(alt) if alt else float("nan"):.2f}')
