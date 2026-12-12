import os
import json
import math
import glob

raw_dir = r"e:\s\e\e_i\peripheral_uart\dataset\raw"
split_json_dir = r"e:\s\e\e_i\peripheral_uart\dataset\split"
split_csv_dir = r"e:\s\e\e_i\peripheral_uart\dataset\csv"
os.makedirs(split_json_dir, exist_ok=True)
os.makedirs(split_csv_dir, exist_ok=True)

# Clean out any old files in target directories
for old_f in glob.glob(os.path.join(split_json_dir, "*.*")):
    os.remove(old_f)
for old_f in glob.glob(os.path.join(split_csv_dir, "*.*")):
    os.remove(old_f)

WINDOW_SIZE = 50
LEAD_SAMPLES = 18
TRAIL_SAMPLES = 32

def detect_peaks(values, gesture_type):
    peaks = []
    n = len(values)
    min_distance = 35
    for i in range(1, n - 1):
        x, y, z = values[i]
        is_candidate = False
        if gesture_type == 'up':
            if z > 15.0 and z >= values[i-1][2] and z >= values[i+1][2]:
                is_candidate = True
        elif gesture_type == 'down':
            val = -x
            if val > 18.0 and val >= -values[i-1][0] and val >= -values[i+1][0]:
                is_candidate = True
        elif gesture_type == 'left':
            if y > 12.0 and y >= values[i-1][1] and y >= values[i+1][1]:
                is_candidate = True
        elif gesture_type == 'right':
            val = -y
            if val > 10.0 and val >= -values[i-1][1] and val >= -values[i+1][1]:
                is_candidate = True
                
        if is_candidate:
            if not peaks or (i - peaks[-1]) >= min_distance:
                peaks.append(i)
            elif (i - peaks[-1]) < min_distance:
                prev = peaks[-1]
                if gesture_type == 'up' and z > values[prev][2]:
                    peaks[-1] = i
                elif gesture_type == 'down' and -x > -values[prev][0]:
                    peaks[-1] = i
                elif gesture_type == 'left' and y > values[prev][1]:
                    peaks[-1] = i
                elif gesture_type == 'right' and -y > -values[prev][1]:
                    peaks[-1] = i
    return peaks

files_by_gesture = {
    'up': sorted(glob.glob(os.path.join(raw_dir, "raw_up_*.json"))),
    'down': sorted(glob.glob(os.path.join(raw_dir, "raw_down_*.json"))),
    'left': sorted(glob.glob(os.path.join(raw_dir, "raw_left_*.json"))),
    'right': sorted(glob.glob(os.path.join(raw_dir, "raw_right_*.json")))
}

extracted_counts = {'up': 0, 'down': 0, 'left': 0, 'right': 0, 'idle': 0}
all_peak_indices_by_file = {}

for gesture, file_list in files_by_gesture.items():
    for fpath in file_list:
        with open(fpath, 'r', encoding='utf-8') as f:
            data = json.load(f)
        values = data['payload']['values']
        peaks = detect_peaks(values, gesture)
        all_peak_indices_by_file[fpath] = peaks
        
        for p in peaks:
            start = p - LEAD_SAMPLES
            end = start + WINDOW_SIZE
            if start < 0 or end > len(values):
                continue
                
            sample_window = values[start:end]
            if len(sample_window) != WINDOW_SIZE:
                continue
                
            extracted_counts[gesture] += 1
            idx = extracted_counts[gesture]
            base_name = f"{gesture}.sample_{idx:03d}"
            
            ei_json = {
                "protected": {
                    "ver": "v1",
                    "alg": "HS256",
                    "iat": 1791620000 + idx
                },
                "signature": "0000000000000000000000000000000000000000000000000000000000000000",
                "payload": {
                    "device_name": "XIAO_BLE_Sense",
                    "device_type": "GESTURE_SENSOR",
                    "interval_ms": 20,
                    "sensors": [
                        {"name": "accX", "units": "m/s2"},
                        {"name": "accY", "units": "m/s2"},
                        {"name": "accZ", "units": "m/s2"}
                    ],
                    "values": sample_window
                }
            }
            with open(os.path.join(split_json_dir, f"{base_name}.json"), 'w', encoding='utf-8') as jf:
                json.dump(ei_json, jf, indent=2)
                
            csv_path = os.path.join(split_csv_dir, f"{base_name}.csv")
            with open(csv_path, 'w', encoding='utf-8') as cf:
                cf.write("timestamp,accX,accY,accZ\n")
                for t, row in enumerate(sample_window):
                    cf.write(f"{t * 20},{row[0]:.4f},{row[1]:.4f},{row[2]:.4f}\n")

# Extract genuine resting IDLE periods across files
idle_candidates = []
for fpath in sorted(glob.glob(os.path.join(raw_dir, "*.json"))):
    with open(fpath, 'r', encoding='utf-8') as f:
        data = json.load(f)
    values = data['payload']['values']
    peaks = all_peak_indices_by_file.get(fpath, [])
    
    last_idx = -50
    for start in range(0, len(values) - 25, 5):
        if start - last_idx < 25:
            continue
        # Far from any active peak
        if any(abs(p - (start + 12)) < 15 for p in peaks):
            continue
        chunk = values[start:start+25]
        xr = max(r[0] for r in chunk) - min(r[0] for r in chunk)
        yr = max(r[1] for r in chunk) - min(r[1] for r in chunk)
        zr = max(r[2] for r in chunk) - min(r[2] for r in chunk)
        score = max(xr, yr, zr)
        if score < 4.5:
            # Stretch/loop 25 quiet samples into a 50-sample (1000 ms) window
            padded = (chunk + chunk[::-1])[:WINDOW_SIZE]
            idle_candidates.append((score, padded))
            last_idx = start

# Sort by lowest variance / quietest first and select 22
idle_candidates.sort(key=lambda x: x[0])
for idle_idx, (_, chunk) in enumerate(idle_candidates[:22], start=1):
    extracted_counts['idle'] += 1
    base_name = f"idle.sample_{idle_idx:03d}"
    ei_json = {
        "protected": {"ver": "v1", "alg": "HS256", "iat": 1791629000 + idle_idx},
        "signature": "0000000000000000000000000000000000000000000000000000000000000000",
        "payload": {
            "device_name": "XIAO_BLE_Sense",
            "device_type": "GESTURE_SENSOR",
            "interval_ms": 20,
            "sensors": [
                {"name": "accX", "units": "m/s2"},
                {"name": "accY", "units": "m/s2"},
                {"name": "accZ", "units": "m/s2"}
            ],
            "values": chunk
        }
    }
    with open(os.path.join(split_json_dir, f"{base_name}.json"), 'w', encoding='utf-8') as jf:
        json.dump(ei_json, jf, indent=2)
    with open(os.path.join(split_csv_dir, f"{base_name}.csv"), 'w', encoding='utf-8') as cf:
        cf.write("timestamp,accX,accY,accZ\n")
        for t, row in enumerate(chunk):
            cf.write(f"{t * 20},{row[0]:.4f},{row[1]:.4f},{row[2]:.4f}\n")

# Create ready-to-upload ZIP archives
import zipfile

zip_csv_path = r"e:\s\e\e_i\peripheral_uart\dataset\edge_impulse_csv_dataset.zip"
with zipfile.ZipFile(zip_csv_path, 'w', zipfile.ZIP_DEFLATED) as zipf:
    for cf in sorted(glob.glob(os.path.join(split_csv_dir, "*.csv"))):
        zipf.write(cf, arcname=os.path.basename(cf))

zip_json_path = r"e:\s\e\e_i\peripheral_uart\dataset\edge_impulse_json_dataset.zip"
with zipfile.ZipFile(zip_json_path, 'w', zipfile.ZIP_DEFLATED) as zipf:
    for jf in sorted(glob.glob(os.path.join(split_json_dir, "*.json"))):
        zipf.write(jf, arcname=os.path.basename(jf))

print("\n=== Dataset Extraction Summary ===")
total = 0
for k, v in extracted_counts.items():
    print(f"  {k.upper()}: {v} clean 1-second samples")
    total += v
print(f"Total clean samples generated: {total}")
print(f"\nArchives created:")
print(f"  CSV zip:  {zip_csv_path} ({os.path.getsize(zip_csv_path)} bytes)")
print(f"  JSON zip: {zip_json_path} ({os.path.getsize(zip_json_path)} bytes)")
