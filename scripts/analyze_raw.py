import os
import glob
import json

raw_dir = r"e:\s\e\e_i\peripheral_uart\dataset\raw"

def analyze_raw():
    for f in sorted(glob.glob(os.path.join(raw_dir, "*.json"))):
        with open(f, 'r') as fp:
            d = json.load(fp)
        vals = d['payload']['values']
        name = os.path.basename(f)
        xs = [v[0] for v in vals]
        ys = [v[1] for v in vals]
        zs = [v[2] for v in vals]
        print(f"{name:15s}: count={len(vals)}, X=[{min(xs):.1f}, {max(xs):.1f}], Y=[{min(ys):.1f}, {max(ys):.1f}], Z=[{min(zs):.1f}, {max(zs):.1f}]")

if __name__ == '__main__':
    analyze_raw()
