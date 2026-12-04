"""Decode one uninterrupted JustFloat CSV capture into three timestamped CSVs."""
import argparse
import csv
from pathlib import Path

AXES = ["lf", "lr", "lw", "rf", "rr", "rw"]
def axes(prefix):
    return [prefix + "_" + a for a in AXES]

COLUMNS = [
    axes("ref") + axes("meas") + ["gx_rad_s","gy_rad_s","gz_rad_s","grav_x","grav_y","grav_z","vx_cmd","wz_cmd","height_cmd"],
    axes("action") + axes("vel_rad_s") + ["lf_tau","lr_tau","lw_current_raw","rf_tau","rr_tau","rw_current_raw","left_length_m","right_length_m","valid_mask"],
    axes("rx_age_us") + axes("rx_interval_us") + axes("controller_output_raw") + ["ready_v1_or_infer_seq_v2_v3","history_ready_v1_or_infer_us_v2_v3","schema"],
]
def decode(src, dst, skip):
    from contextlib import ExitStack
    dst.mkdir(parents=True, exist_ok=True)
    prev_seq = prev_t = None
    elapsed = lost = count = 0
    with ExitStack() as ctx:
        out = []
        for name, cols in zip(("motion","actuation","timing"), COLUMNS):
            w = csv.writer(ctx.enter_context((dst/(name+".csv")).open("w",newline="",encoding="utf-8")))
            w.writerow(["seq","t_us","mode","control_us"]+cols); out.append(w)
        reader = csv.reader(ctx.enter_context(src.open(encoding="utf-8-sig",newline="")))
        for line, row in enumerate(reader,1):
            if not row: continue
            cells = row[skip:]
            if len(cells)!=27: raise ValueError(f"Line {line}: expected 27 channels; check --skip-columns")
            try: v=list(map(float,cells))
            except ValueError:
                if line==1: continue
                raise
            n,hi,lo,page=map(int,v[:4])
            if any(x!=y for x,y in zip((n,hi,lo,page),v[:4])) or not all(0<=x<=65535 for x in (n,hi,lo)) or page not in range(3):
                raise ValueError(f"Line {line}: invalid JustFloat metadata")
            t=(hi<<16)|lo
            if prev_seq is not None:
                delta=(n-prev_seq)&65535; dt=(t-prev_t)&0xffffffff
                if not delta or not dt or dt>=0x80000000: raise ValueError(f"Line {line}: duplicate/reset; split capture")
                lost+=delta-1;elapsed+=dt
            prev_seq,prev_t=n,t;out[page].writerow([n,elapsed,*v[4:]]);count+=1
    return count,lost
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("csv",type=Path);p.add_argument("out",type=Path)
    p.add_argument("--skip-columns",type=int,default=0,help="leading PC timestamp/index columns to ignore")
    a=p.parse_args();n,g=decode(a.csv,a.out,a.skip_columns);print(f"{n} frames; {g} missing robot ticks between received frames")
