"""Check one VOFA spring-on capture. No NumPy or interpolation of missing feedback."""
import argparse
import csv
import math
import statistics
from collections import deque
from pathlib import Path


def audit(path, side, plan):
    mask = 3 if side == 'left' else 12
    expected = set(range(7, 207)) if plan in ('full', 'grid') else set()
    if plan == 'check':
        expected = {17, 18, 117, 118, 197, 198}
    wanted = set()
    if plan in ('full', 'dynamic'):
        wanted.update((p, 5, 3, m) for p in range(7) for m in (9, 10, 11))
        wanted.update((p, 0, j, 1) for p in range(7) for j in range(4))
    if plan == 'check':
        wanted = {(0, 5, 3, 9), (0, 0, 3, 1)}
    visits, motions = set(), set()
    block = deque(maxlen=250)
    prev = key = pre = center = None
    gaps = missing = bad = clipped = 0
    started = releasing = done = False
    peak = temp = 0.
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.reader(stream)
        header = next(rows)
        cols = [header.index('I' + str(i)) for i in range(27)]
        for line, raw in enumerate(rows, 2):
            y = [float(raw[i]) for i in cols]
            if not all(map(math.isfinite, y)):
                raise ValueError(f'第 {line} 行存在非有限值')
            seq, hi, lo, word, code, flags = map(int, y[:6])
            state, trial, axis, phase = word & 15, word >> 4 & 15, word >> 8 & 3, word >> 10 & 7
            point, mode = divmod(code, 256)
            if state == 6:
                raise ValueError(f'第 {line} 行 FAULT，点 {point}，检查 Ozone run.fault')
            if state == 5 and started:
                if code != 62221 or not releasing or flags >> 18 or max(abs(y[11]), abs(y[20])) > .001:
                    raise ValueError('未确认末端释放和撤输出')
                done = phase == 3
                if not done:
                    raise ValueError('采集结束但有被跳过项，检查 phase=6 和 run.rejected')
                continue
            if state not in (3, 4):
                if started and not done:
                    raise ValueError(f'第 {line} 行中止')
                continue
            if done or (not started and (state != 3 or point != 240)):
                raise ValueError('应只导出一轮，包含从长端开始内收的记录')
            if word >> 14 != (26 if side == 'left' else 27):
                raise ValueError('侧别或格式不符')
            started = True
            now = hi * 65536 + lo
            valid = (flags & mask) == mask and (flags >> 12 & mask) == mask and flags >> 18 == mask
            bad += int(not valid)
            clipped += int(phase == 7 or bool(flags & 256))
            peak = max(peak, abs(y[11]), abs(y[20]))
            temp = max(temp, y[14], y[23])
            if prev:
                step = (seq - prev[0]) % 65536
                if step != 1 or not 0 < (now - prev[1]) % 2**32 <= 3000:
                    gaps += 1
                    missing += max(0, step - 1)
                    block.clear()
            prev = (seq, now)
            if point == 242 and mode == 13:
                releasing = True
                if y[11] > .001 or abs(y[11] + y[20]) > .001:
                    raise ValueError(f'第 {line} 行释放力矩异常')
            item = (point, trial, axis, mode)
            if key != item or phase == 6:
                key, pre, center = item, None, None
                block.clear()
                low = high = 0.
                count = 0
            if trial == 9 and mode == 14:
                sign = 1 if (point - 7) % 2 else -1
                delta = math.remainder(y[8] - y[17], 2 * math.pi)
                still = valid and max(abs(y[9]), abs(y[18])) < .08
                if phase == 5 and still:
                    target = .200 + .100 * ((point - 7) // 20) / 9
                    desired = -2 * math.acos((target**2 + .210**2 - .248**2) / (.42 * target))
                    if abs(math.remainder(y[7] - y[16] - desired + .110 * sign, 2 * math.pi)) < .002:
                        pre = delta
                if phase != 1 or not still or pre is None or sign * (delta - pre) < .020:
                    block.clear()
                    continue
                block.append(y)
                if point not in visits and len(block) == 250:
                    if (all(max(r[j] for r in block) - min(r[j] for r in block) <= .003 for j in (8, 17))
                            and all(statistics.pstdev(r[j] for r in block) <= .2 for j in (12, 21))):
                        visits.add(point)
            elif trial in (0, 5):
                if phase == 5:
                    center = (y[7], y[16])
                    low = high = 0.
                    count = 0
                elif phase == 2 and valid and center is not None:
                    front, rear = y[8] - center[0], y[17] - center[1]
                    u = (front, rear, (front + rear) / 2, (front - rear) / 2)[axis]
                    low, high = min(u, low), max(u, high)
                    count += 1
                    minimum = 11000 if trial == 0 else {9: 1400, 10: 550, 11: 550}[mode]
                    if count >= minimum and low <= -.010 and high >= .010:
                        motions.add(item)
    print(f'{side} / {plan}：正常完成 {done}，跳帧 {gaps} 处，约缺 {missing} 帧，反馈异常 {bad}，限幅 {clipped}')
    print(f'指令峰值 {peak:.2f} N·m，温度峰值 {temp:.0f} °C')
    print('静态合格', len(visits), '/', len(expected), '缺失 ID', sorted(expected - visits))
    print('动态覆盖', len(motions), '/', len(wanted), '缺失 (点,试验,轴,模式)', sorted(wanted - motions))
    return int(not done or bad or clipped or visits != expected or motions != wanted)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--side', choices=['left', 'right'], default='left')
    parser.add_argument('--plan', choices=['check', 'full', 'dynamic', 'grid'], default='check')
    args = parser.parse_args()
    raise SystemExit(audit(args.csv, args.side, args.plan))
