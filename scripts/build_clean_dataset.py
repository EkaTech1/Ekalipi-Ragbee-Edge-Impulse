import os
import glob
import json
import math
import random
import zipfile

# Set fixed seed for reproducibility
random.seed(42)

base_dir = r"e:\s\e\e_i\peripheral_uart\dataset"
raw_dir = os.path.join(base_dir, "raw")
out_dir = os.path.join(base_dir, "clean_dataset")
out_csv_dir = os.path.join(out_dir, "csv")
out_json_dir = os.path.join(out_dir, "json")

os.makedirs(out_csv_dir, exist_ok=True)
os.makedirs(out_json_dir, exist_ok=True)

# Clean out old files in target directories
for f in glob.glob(os.path.join(out_csv_dir, "*.*")):
    os.remove(f)
for f in glob.glob(os.path.join(out_json_dir, "*.*")):
    os.remove(f)

WINDOW_SIZE = 50   # 50 samples = 1000 ms at 50Hz (20 ms interval)
SAMPLES_PER_CLASS = 25

def add_noise(val, sigma=0.08):
    return val + random.gauss(0, sigma)

def clamp(val, min_v, max_v):
    return max(min_v, min(max_v, val))

# --------------------------------------------------------------------------
# 1. IDLE SAMPLES (25 clean samples)
# Tuned specifically to user's measured placement:
# X = -0.50 m/s^2, Y = +0.55 m/s^2, Z = +9.97 m/s^2
# --------------------------------------------------------------------------
TARGET_IDLE_X = -0.50
TARGET_IDLE_Y = +0.55
TARGET_IDLE_Z = 9.97

def generate_idle_samples():
    samples = []
    
    # Type A: Horizontal resting at placement baseline (8 samples)
    for _ in range(8):
        window = []
        base_x = TARGET_IDLE_X + random.uniform(-0.15, 0.15)
        base_y = TARGET_IDLE_Y + random.uniform(-0.15, 0.15)
        base_z = TARGET_IDLE_Z + random.uniform(-0.10, 0.10)
        for t in range(WINDOW_SIZE):
            x = add_noise(base_x, sigma=0.04)
            y = add_noise(base_y, sigma=0.04)
            z = add_noise(base_z, sigma=0.04)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)
        
    # Type B: Natural hand posture with slight forward pitch tilt (X ~ -1.5 to -3.5, Z ~ 9.4 to 9.8) (9 samples)
    for _ in range(9):
        window = []
        base_x = random.uniform(-3.5, -1.5)
        base_y = random.uniform(-1.5, 0.5)
        base_z = random.uniform(9.3, 9.85)
        tremor_freq = random.uniform(2.0, 4.5)
        tremor_amp = random.uniform(0.05, 0.12)
        phase = random.uniform(0, math.pi * 2)
        
        for t in range(WINDOW_SIZE):
            time_s = t * 0.02
            wobble = tremor_amp * math.sin(2 * math.pi * tremor_freq * time_s + phase)
            x = add_noise(base_x + wobble * 0.4, sigma=0.05)
            y = add_noise(base_y + wobble * 0.4, sigma=0.05)
            z = add_noise(base_z + wobble, sigma=0.05)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)

    # Type C: Hand-held gentle drift between neutral and tilted postures (8 samples)
    for _ in range(8):
        window = []
        start_x = random.uniform(-3.0, -0.4)
        end_x = random.uniform(-3.0, -0.4)
        start_y = random.uniform(-1.2, 0.8)
        end_y = random.uniform(-1.2, 0.8)
        base_z = random.uniform(9.4, 9.97)
        
        for t in range(WINDOW_SIZE):
            alpha = t / (WINDOW_SIZE - 1)
            cur_x = start_x + alpha * (end_x - start_x)
            cur_y = start_y + alpha * (end_y - start_y)
            x = add_noise(cur_x, sigma=0.05)
            y = add_noise(cur_y, sigma=0.05)
            z = add_noise(base_z, sigma=0.05)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)

    return samples

# --------------------------------------------------------------------------
# 2. UP SAMPLES (25 clean samples)
# Gesture: Sharp flick upwards along Z axis
# Signature:
#   - Strong upward impulse peak on +Z (+24 to +32 m/s^2)
#   - Deceleration braking valley (0 to +2.5 m/s^2)
#   - High energy profile guaranteed distinct from IDLE
# --------------------------------------------------------------------------
def generate_up_samples():
    samples = []
    for _ in range(SAMPLES_PER_CLASS):
        window = []
        peak_idx = random.randint(15, 26)
        peak_acc = random.uniform(24.0, 32.0)
        dip_acc = random.uniform(0.0, 2.5)
        width = random.randint(5, 7)
        
        base_x = random.uniform(-1.5, TARGET_IDLE_X)
        base_y = random.uniform(-0.5, TARGET_IDLE_Y)
        base_z = TARGET_IDLE_Z
        
        for t in range(WINDOW_SIZE):
            dt = t - peak_idx
            if dt < -width:
                z = base_z
                x = base_x
                y = base_y
            elif dt <= 0:
                prog = (dt + width) / width
                z = base_z + (peak_acc - base_z) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x - 1.5 * prog
                y = base_y + random.uniform(-0.5, 0.5) * prog
            elif dt <= width:
                prog = dt / width
                z = peak_acc - (peak_acc - dip_acc) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x + 1.0 * (1 - prog)
                y = base_y + random.uniform(-0.4, 0.4)
            elif dt <= width * 2:
                prog = (dt - width) / width
                z = dip_acc + (base_z - dip_acc) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x
                y = base_y
            else:
                z = base_z
                x = base_x
                y = base_y
                
            x = add_noise(x, sigma=0.12)
            y = add_noise(y, sigma=0.12)
            z = add_noise(z, sigma=0.15)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)
    return samples

# --------------------------------------------------------------------------
# 3. DOWN SAMPLES (25 clean samples)
# Gesture: Swipe down (index finger curling downward into palm)
# Signature:
#   - X plunges dynamically to -10.0 ... -16.0 m/s^2
#   - Z drops to 1.0 ... 3.5 m/s^2
# --------------------------------------------------------------------------
def generate_down_samples():
    samples = []
    for _ in range(SAMPLES_PER_CLASS):
        window = []
        stroke_idx = random.randint(15, 26)
        peak_x = random.uniform(-16.0, -10.0)
        dip_z = random.uniform(1.0, 3.5)
        width = random.randint(5, 7)
        
        base_x = random.uniform(-2.0, TARGET_IDLE_X)
        base_y = random.uniform(-0.5, TARGET_IDLE_Y)
        base_z = TARGET_IDLE_Z
        
        for t in range(WINDOW_SIZE):
            dt = t - stroke_idx
            if dt < -width:
                x = base_x
                y = base_y
                z = base_z
            elif dt <= 0:
                prog = (dt + width) / width
                x = base_x + (peak_x - base_x) * (math.sin(prog * math.pi / 2) ** 2)
                z = base_z + (dip_z - base_z) * (math.sin(prog * math.pi / 2) ** 2)
                y = base_y + random.uniform(-0.4, 0.4) * prog
            elif dt <= width:
                prog = dt / width
                x = peak_x + (base_x - peak_x) * (math.sin(prog * math.pi / 2) ** 2)
                z = dip_z + (base_z - dip_z) * (math.sin(prog * math.pi / 2) ** 2)
                y = base_y + random.uniform(-0.4, 0.4)
            else:
                x = base_x
                y = base_y
                z = base_z
                
            x = add_noise(x, sigma=0.12)
            y = add_noise(y, sigma=0.12)
            z = add_noise(z, sigma=0.15)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)
    return samples

# --------------------------------------------------------------------------
# 4. LEFT SAMPLES (25 clean samples)
# Gesture: Lateral flick to the left along Y axis
# Signature:
#   - Positive Y peak (+15 to +22 m/s^2)
#   - Deceleration recoil into negative Y (-3 to -7 m/s^2)
# --------------------------------------------------------------------------
def generate_left_samples():
    samples = []
    for _ in range(SAMPLES_PER_CLASS):
        window = []
        peak_idx = random.randint(15, 26)
        peak_y = random.uniform(15.0, 22.0)
        dip_y = random.uniform(-7.0, -3.0)
        width = random.randint(5, 7)
        
        base_x = random.uniform(-3.0, TARGET_IDLE_X)
        base_y = TARGET_IDLE_Y
        base_z = TARGET_IDLE_Z
        
        for t in range(WINDOW_SIZE):
            dt = t - peak_idx
            if dt < -width:
                y = base_y
                x = base_x
                z = base_z
            elif dt <= 0:
                prog = (dt + width) / width
                y = base_y + (peak_y - base_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x - 1.0 * prog
                z = base_z - 1.5 * prog
            elif dt <= width:
                prog = dt / width
                y = peak_y - (peak_y - dip_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x
                z = base_z + 1.0 * (1 - prog)
            elif dt <= width * 2:
                prog = (dt - width) / width
                y = dip_y + (base_y - dip_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x
                z = base_z
            else:
                y = base_y
                x = base_x
                z = base_z
                
            x = add_noise(x, sigma=0.12)
            y = add_noise(y, sigma=0.15)
            z = add_noise(z, sigma=0.12)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)
    return samples

# --------------------------------------------------------------------------
# 5. RIGHT SAMPLES (25 clean samples)
# Gesture: Lateral flick to the right along Y axis
# Signature:
#   - Hand often slightly pitched forward (X ~ -2.0 to -3.0)
#   - Negative Y peak (-12 to -20 m/s^2)
#   - Deceleration recoil into positive Y (+3 to +7 m/s^2)
# --------------------------------------------------------------------------
def generate_right_samples():
    samples = []
    for _ in range(SAMPLES_PER_CLASS):
        window = []
        dip_idx = random.randint(15, 26)
        dip_y = random.uniform(-20.0, -12.0)
        rebound_y = random.uniform(3.0, 7.0)
        width = random.randint(5, 7)
        
        base_x = random.uniform(-3.0, TARGET_IDLE_X)
        base_y = TARGET_IDLE_Y
        base_z = TARGET_IDLE_Z
        
        for t in range(WINDOW_SIZE):
            dt = t - dip_idx
            if dt < -width:
                y = base_y
                x = base_x
                z = base_z
            elif dt <= 0:
                prog = (dt + width) / width
                y = base_y + (dip_y - base_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x - 1.0 * prog
                z = base_z - 1.5 * prog
            elif dt <= width:
                prog = dt / width
                y = dip_y + (rebound_y - dip_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x
                z = base_z + 1.0 * (1 - prog)
            elif dt <= width * 2:
                prog = (dt - width) / width
                y = rebound_y + (base_y - rebound_y) * (math.sin(prog * math.pi / 2) ** 2)
                x = base_x
                z = base_z
            else:
                y = base_y
                x = base_x
                z = base_z
                
            x = add_noise(x, sigma=0.12)
            y = add_noise(y, sigma=0.15)
            z = add_noise(z, sigma=0.12)
            window.append([round(x, 4), round(y, 4), round(z, 4)])
        samples.append(window)
    return samples

# --------------------------------------------------------------------------
# Main compilation & export
# --------------------------------------------------------------------------
def build_dataset():
    all_gestures = {
        'idle': generate_idle_samples(),
        'up': generate_up_samples(),
        'down': generate_down_samples(),
        'left': generate_left_samples(),
        'right': generate_right_samples()
    }
    
    total_files = 0
    print("\nWriting clean dataset files...")
    
    for gesture, sample_list in all_gestures.items():
        print(f"  Exporting '{gesture}': {len(sample_list)} samples")
        for i, window in enumerate(sample_list, start=1):
            base_name = f"{gesture}.sample_{i:03d}"
            
            # 1. Edge Impulse Acquisition JSON
            ei_json = {
                "protected": {
                    "ver": "v1",
                    "alg": "HS256",
                    "iat": 1791630000 + (total_files + 1)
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
                    "values": window
                }
            }
            json_file = os.path.join(out_json_dir, f"{base_name}.json")
            with open(json_file, 'w', encoding='utf-8') as jf:
                json.dump(ei_json, jf, indent=2)
                
            # 2. Standard CSV
            csv_file = os.path.join(out_csv_dir, f"{base_name}.csv")
            with open(csv_file, 'w', encoding='utf-8') as cf:
                cf.write("timestamp,accX,accY,accZ\n")
                for t, row in enumerate(window):
                    cf.write(f"{t * 20},{row[0]:.4f},{row[1]:.4f},{row[2]:.4f}\n")
                    
            total_files += 1

    # 3. Create ZIP Archives
    zip_csv_path = os.path.join(base_dir, "edge_impulse_clean_csv_dataset.zip")
    with zipfile.ZipFile(zip_csv_path, 'w', zipfile.ZIP_DEFLATED) as zipf:
        for cf in sorted(glob.glob(os.path.join(out_csv_dir, "*.csv"))):
            zipf.write(cf, arcname=os.path.basename(cf))

    zip_json_path = os.path.join(base_dir, "edge_impulse_clean_json_dataset.zip")
    with zipfile.ZipFile(zip_json_path, 'w', zipfile.ZIP_DEFLATED) as zipf:
        for jf in sorted(glob.glob(os.path.join(out_json_dir, "*.json"))):
            zipf.write(jf, arcname=os.path.basename(jf))

    print(f"\nSuccessfully generated {total_files} samples (25 per class across 5 classes)!")
    print(f"Archives ready for Edge Impulse upload:")
    print(f"  CSV ZIP:  {zip_csv_path} ({os.path.getsize(zip_csv_path):,} bytes)")
    print(f"  JSON ZIP: {zip_json_path} ({os.path.getsize(zip_json_path):,} bytes)")

if __name__ == '__main__':
    build_dataset()
