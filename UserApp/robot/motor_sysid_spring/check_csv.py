"""Check one VOFA spring-on capture. No NumPy or interpolation of missing feedback."""
import argparse
import csv
import math
import statistics
import re
from collections import deque
from pathlib import Path

# Match kStaticTolerance and allow half a digit for four-decimal VOFA exports.
STATIC_LIMIT_RAD = .010
CSV_LIMIT_RAD = STATIC_LIMIT_RAD + .00005


def makeup_ids():
    """Read the right PART1 replacement list directly from the firmware."""
    text = Path(__file__).with_name('makeup.h').read_text(encoding='utf8')
    table = text.split('kMakeupIds[] = {', 1)[1].split('}', 1)[0]
    ids = [int(value) for value in table.split(',') if value.strip()]
    if len(ids) != 115 or len(set(ids)) != 115 or not set(ids) <= set(range(7, 227)):
        raise ValueError('右腿 PART1 补测表不完整或 ID 重复')
    return set(ids)


def goals(plan):
    if plan == 'retest':
        # Right captures 1..5: seven complete static pairs, P2 triangles and five chirps.
        expected = {i + d for i in (99, 105, 113, 119, 135, 163, 205) for d in (0, 1)}
        wanted = {(2, 5, axis, mode) for axis in (0, 1, 3) for mode in (9, 10, 11)}
        wanted.update((point, 0, 3, 1) for point in (1, 2, 4, 5))
        wanted.add((5, 0, 2, 1))
        return expected, wanted
    if plan == 'makeup':
        return makeup_ids(), goals('part1')[1]
    if plan == 'check':
        return {17, 18, 117, 118, 197, 198}, {(0, 5, 3, 9), (0, 0, 3, 1)}
    extended = plan.startswith('extended') or plan in ('part1', 'part2')
    expected, wanted = set(), set()
    if plan in ('part1', 'full', 'grid', 'extended', 'extended-grid'):
        expected = set(range(7, 227 if extended else 207))
    if plan in ('part1', 'part2', 'full', 'dynamic', 'extended', 'extended-dynamic'):
        bands = {'part1': range(1), 'part2': range(1, 10)}
        for point in bands.get(plan, range(10 if extended else 7)):
            axes = (0, 1, 2, 3) if not point else (0, 1, 3)
            if not extended:
                axes = (3,)
            wanted.update((point, 5, axis, mode) for axis in axes for mode in (9, 10, 11))
            wanted.update((point, 0, axis, 1) for axis in range(4))
    return expected, wanted


def min_frames(trial, axis, mode, extended):
    if trial == 0:
        return 11000
    # Lower bound for a reduced-amplitude retry, allowing for recording gaps.
    peak = (.050 if axis == 3 else .100) if extended else .066
    speed, cycles = {9: (.2, 3), 10: (.5, 3), 11: (1., 6)}[mode]
    return int(.9 * .76 * 500 * 4 * peak * cycles / speed)


def load_targets(side):
    """Read the same ID table used at compile time. Check the shot against its actual target."""
    text = Path(__file__).with_name('matched.h').read_text(encoding='utf8')
    sections = text.split('#elif SYSID_TEST_SIDES == 2')
    table = sections[0 if side == 'left' else 1]
    pattern = r'\{(-?[\d.]+)f, (-?[\d.]+)f\}, // (\d+) [MS](!?)'
    results = {int(i): (float(f), float(r), bool(flag)) for f, r, i, flag in re.findall(pattern, table)}
    if set(results) != set(range(7, 227)):
        raise ValueError('不完整的实测目标表')
    return results


def delta_for_length(length):
    return -2 * math.acos((length**2 + .210**2 - .248**2) / (.42 * length))


def audit(path, side, plan, report=None):
    if plan in ('makeup', 'retest') and side != 'right':
        raise ValueError('本次补测仅适用于右腿')
    mask = 3 if side == 'left' else 12
    expected, wanted = goals(plan)
    extended = plan.startswith('extended') or plan in ('part1', 'part2', 'makeup', 'retest')
    targets = load_targets(side) if extended and expected else {}
    plateaus = {}
    pre_min, pre_max = delta_for_length(.186), delta_for_length(.313)
    visits, motions = set(), set()
    block = deque(maxlen=250)
    prev = key = pre = center = None
    gaps = missing = bad = clipped = 0
    started = releasing = done = skipped = False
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
                if phase not in (3, 6):
                    raise ValueError('错误的完成阶段')
                done, skipped = True, phase == 6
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
                if phase == 6:
                    motions.discard(item)
                    if trial == 9 and mode == 14:
                        visits.discard(point)
                        plateaus.pop(point, None)
                key, pre, center = item, None, None
                block.clear()
                low = high = 0.
                count = 0
            if trial == 9 and mode == 14:
                if point not in expected:
                    raise ValueError(f'第 {line} 行静态 ID 不属于 {plan}')
                sign = 1 if (point - 7) % 2 else -1
                if sign != (-1 if word & 8192 else 1):
                    raise ValueError(f'静态 ID {point} 方向不符')
                delta = math.remainder(y[8] - y[17], 2 * math.pi)
                still = valid and max(abs(y[9]), abs(y[18])) < .08
                if phase == 5 and still:
                    if extended:
                        front, rear, _ = targets[point]
                        desired = min(pre_max, max(pre_min, front - rear - .110 * sign))
                    else:
                        desired = delta_for_length(.200 + .100 * ((point - 7) // 20) / 9) - .110 * sign
                    if abs(math.remainder(y[7] - y[16] - desired, 2 * math.pi)) < .002:
                        pre = delta
                if phase == 1 and extended:
                    front, rear, _ = targets[point]
                    if max(abs(math.remainder(y[k]-a, 2*math.pi))
                           for k, a in ((7, front), (16, rear))) > .000052:
                        raise ValueError(f'第 {line} 行参考角与 {side} 无簧实测表 ID {point} 不符')
                    still = still and max(abs(math.remainder(y[k]-a, 2*math.pi))
                                         for k, a in ((8, front), (17, rear))) <= CSV_LIMIT_RAD
                if phase != 1 or not still or pre is None or sign * (delta - pre) < .020:
                    block.clear()
                    continue
                block.append(y)
                if point not in visits and len(block) == 250:
                    if (all(max(r[j] for r in block) - min(r[j] for r in block) <= .003 for j in (8, 17))
                            and all(statistics.pstdev(r[j] for r in block) <= .2 for j in (12, 21))):
                        visits.add(point)
                        if extended:
                            front, rear, flagged = targets[point]
                            q = [a + statistics.mean(math.remainder(r[k]-a, 2*math.pi) for r in block)
                                 for k, a in ((8, front), (17, rear))]
                            plateaus[point] = dict(side=side, visit=point, sign=sign, aim_only=int(flagged),
                                                    front_rad=q[0], rear_rad=q[1],
                                                    front_error_rad=q[0]-front, rear_error_rad=q[1]-rear,
                                                    front_nm=statistics.mean(r[12] for r in block),
                                                    rear_nm=statistics.mean(r[21] for r in block))
            elif trial in (0, 5):
                if item not in wanted:
                    raise ValueError(f'第 {line} 行动态项目 {item} 不属于 {plan}')
                if phase == 5:
                    center = (y[7], y[16])
                    low = high = 0.
                    count = 0
                elif phase == 2 and valid and center is not None:
                    front = math.remainder(y[8] - center[0], 2 * math.pi)
                    rear = math.remainder(y[17] - center[1], 2 * math.pi)
                    u = (front, rear, (front + rear) / 2, (front - rear) / 2)[axis]
                    low, high = min(u, low), max(u, high)
                    count += 1
                    minimum = min_frames(trial, axis, mode, extended)
                    if count >= minimum and low <= -.010 and high >= .010:
                        motions.add(item)
    print(f'{side} / {plan}：已释放 {done}，跳过项目 {skipped}，跳帧 {gaps} 处，约缺 {missing} 帧，反馈异常 {bad}，限幅 {clipped}')
    print(f'指令峰值 {peak:.2f} N·m，温度峰值 {temp:.0f} °C')
    paired = {i for i in expected if i % 2 and i + 1 in expected}
    pairs = sum(i in visits and i + 1 in visits for i in paired)
    print('静态合格', len(visits), '/', len(expected), '批内双向', pairs, '/', len(paired), '缺失 ID', sorted(expected - visits))
    print('动态覆盖', len(motions), '/', len(wanted), '缺失 (点,试验,轴,模式)', sorted(wanted - motions))
    if plateaus:
        worst = max(max(abs(r['front_error_rad']), abs(r['rear_error_rad'])) for r in plateaus.values())
        print(f'稳定段均值与无簧目标的单轴最大差 {worst:.5f} rad；无簧仅瞄准 ID',
              sorted(v for v, r in plateaus.items() if r['aim_only']))
        if report:
            if Path(report).resolve() == path.resolve():
                raise ValueError('不要覆盖原始记录')
            with Path(report).open('w', newline='', encoding='utf-8-sig') as stream:
                writer = csv.DictWriter(stream, list(next(iter(plateaus.values()))))
                writer.writeheader()
                writer.writerows(plateaus[v] for v in sorted(plateaus))
    return int(not done or skipped or bad or clipped or visits != expected or motions != wanted)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--side', choices=['left', 'right'], default='left')
    parser.add_argument('--plan', choices=['part1', 'part2', 'makeup', 'retest', 'check', 'full', 'dynamic', 'grid',
                                          'extended', 'extended-grid', 'extended-dynamic'], default='part1')
    parser.add_argument('--report', type=Path, help='另存通过的静态平台与原无簧目标的匹配残差')
    args = parser.parse_args()
    if args.plan in ('makeup', 'retest') and args.side != 'right':
        parser.error('makeup 和 retest 是右腿专用补测，请使用 --side right')
    raise SystemExit(audit(args.csv, args.side, args.plan, args.report))
