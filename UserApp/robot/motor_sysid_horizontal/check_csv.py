"""Audit a bench VOFA run using measured positions and fresh, contiguous 0.5 s windows."""
import argparse
import csv
import math
import statistics
from collections import Counter, deque
from pathlib import Path


def angle_diff(x):
    return math.remainder(x, 2 * math.pi)


def grid_result(samples, visit):
    # Times are relative to the first recorded frame of this visit, in microseconds.
    origin = samples[0][0]
    sign = 1 if (visit - 7) % 2 else -1
    pre = []
    tail = deque()
    for now, row, healthy, continuous in samples:
        dt = now - origin
        phase = (int(row[3]) >> 10) & 7
        still = healthy and max(abs(row[9]), abs(row[18])) < 0.08
        if still and 1700000 <= dt < 2700000:
            pre.append(angle_diff(row[8] - row[17]))
        if not continuous:
            tail.clear()
        if phase != 1 or not still:
            tail.clear()
            continue
        tail.append((now, row))
        while now - tail[0][0] > 501000:
            tail.popleft()
        if now - tail[0][0] < 490000 or len(tail) < 246:
            continue
        block = [r for _, r in tail]
        actual = statistics.mean(angle_diff(r[8] - r[17]) for r in block)
        if not pre or max(sign * angle_diff(actual - d) for d in pre) < 0.020:
            continue
        if any(max(r[i] for r in block) - min(r[i] for r in block) > 0.003 for i in (8, 17)):
            continue
        if max(statistics.pstdev(r[i] for r in block) for i in (12, 21)) > 0.2:
            continue
        return True
    return False


def upright_trials():
    trials = set()
    for point in range(10):
        for axis in range(4):
            trials.add((point, 0, axis, 1, 1))
            if point == 0 or axis < 2:
                for mode in (9, 10, 11):
                    trials.add((point, 5, axis, mode, 1))
        for axis in (0, 1):
            for direction in (-1, 1):
                trials.add((point, 3, axis, 3, direction))
                if point in (0, 2, 3, 7, 8):
                    trials.add((point, 4, axis, 8, direction))
    return trials


def audit(path, plan, side):
    mask = 3 if side == 'left' else 12
    expected = {17, 18, 117, 118, 197, 198} if plan == 'check' else set(range(7, 207))
    if plan == 'dynamic':
        expected.clear()
    required = None
    if plan in ('upright-full', 'extended'):
        expected = set(range(7, 227))
        required = upright_trials()
    elif plan == 'validate':
        expected = {7 + 2 * (11 * row + col) + d for row in (0, 5, 9)
                    for col in (0, 3, 5, 7, 10) for d in (0, 1)}
        required = {(point, 0, axis, 1, 1) for point in (1, 2, 3, 6, 7, 9) for axis in (2, 3)}
    passed = set()
    visit = None
    samples = []
    dynamic = set()
    outcomes = {}
    seen = False
    done = False
    gaps = missing = clipped = bad = 0
    prev_seq = prev_ts = None
    clock = 0
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        header = next(reader)
        index = [header.index(f'I{i}') for i in range(27)]
        for line, raw in enumerate(reader, 2):
            row = [float(raw[i]) for i in index]
            if not all(map(math.isfinite, row)):
                raise ValueError(f'第 {line} 行有非有限值')
            seq, high, low, word, code, flags = map(int, row[:6])
            state, trial, axis, phase = word & 15, word >> 4 & 15, word >> 8 & 3, word >> 10 & 7
            point, mode = divmod(code, 256)
            if state == 6:
                raise ValueError(f'第 {line} 行出现 FAULT，检查本次起始姿态、反馈和限位')
            if state == 8 and seen:
                done = True
                end_phase = phase
                continue
            if state != 4:
                if seen and not done:
                    raise ValueError(f'第 {line} 行中止，需单独导出连续运行段')
                continue
            if done:
                raise ValueError('包含多轮测试，请每次双上单独导出')
            if word >> 17 != 3 or (word >> 15 & 3) != 1 or (word >> 14 & 1) != (side == 'right'):
                raise ValueError('VOFA 格式或左右侧不符')
            ts = high * 65536 + low
            continuous = True
            if seen:
                delta = (ts - prev_ts) % 2**32
                seq_step = (seq - prev_seq) % 65536
                continuous = seq_step == 1 and 0 < delta <= 3000
                if not continuous:
                    gaps += 1
                    missing += max(0, seq_step - 1)
                clock += delta
            prev_seq, prev_ts = seq, ts
            seen = True
            valid = flags >> 18 == mask and (flags >> 12 & mask) == mask and (flags & mask) == mask
            bad += int(not valid)
            clipped += int(bool(flags & 256))
            if trial == 9:
                if mode != 14 or point not in expected:
                    raise ValueError('静态访问编号不符，请检查计划与固件')
                if point != visit:
                    if samples and grid_result(samples, visit):
                        passed.add(visit)
                    visit = point
                    samples = []
                samples.append((clock, row, valid and not flags & 256, continuous))
            elif phase != 5:
                key = (point, trial, axis, mode, -1 if word & 8192 else 1)
                if phase == 2:
                    dynamic.add(key)
                if trial == 4 and phase in (4, 6, 7):
                    outcomes[key] = phase
    if samples and grid_result(samples, visit):
        passed.add(visit)
    pairs = sum(i in passed and i + 1 in passed for i in expected if (i - 7) % 2 == 0)
    counts = Counter(k[1] for k in dynamic)
    wanted = {0: 1} if plan == 'check' else {} if plan == 'grid' else {4: 12, 5: 48, 0: 28, 3: 28}
    print(f'{side} / {plan}，结束保持 {done}，跳帧 {gaps} 处，估计缺 {missing} 帧，异常反馈 {bad} 帧，限幅 {clipped} 帧')
    if expected:
        print(f'合格停留 {len(passed)}/{len(expected)}，双向成对 {pairs}/{len(expected)//2}')
        print('缺失或不合格的访问 ID', sorted(expected - passed))
    if wanted:
        print(f'激励段计数：起动 {counts[4]}，三角 {counts[5]}，扫频 {counts[0]}，阶跃 {counts[3]}')
        print('未通过的起动 (点, 试验, 轴, 模式, 方向)', [k for k, v in outcomes.items() if v != 4])
    if required is not None:
        if dynamic != required:
            print('缺失动态段', sorted(required - dynamic), '额外动态段', sorted(dynamic - required))
            return 1
        wanted = Counter(key[1] for key in required)
    if not done or end_phase != 3 or passed != expected or counts != wanted or bad or clipped:
        return 1
    if sum(v == 4 for v in outcomes.values()) != wanted.get(4, 0):
        return 1
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--plan', choices=['check', 'grid', 'dynamic', 'full', 'upright-full', 'validate', 'extended'], default='check')
    parser.add_argument('--side', choices=['left', 'right'], default='right')
    args = parser.parse_args()
    raise SystemExit(audit(args.csv, args.plan, args.side))
