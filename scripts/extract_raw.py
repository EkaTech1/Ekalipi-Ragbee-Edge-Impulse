import json
import re

transcript_path = r"C:\Users\Admin\.gemini\antigravity-ide\brain\78d7f8be-bb1c-4261-8c02-c85242332538\.system_generated\logs\transcript_full.jsonl"

found_payloads = {}

with open(transcript_path, 'r', encoding='utf-8') as f:
    text = f.read()

# Pattern matching Edge Impulse acquisition json
# Look for {"protected":{...},"signature":"...","payload":{...}}
pattern = r'(\{"protected":\{"ver":"v1"[^}]*\},"signature":"[a-f0-9]+","payload":\{"device_name":[^}]*?"values":\[\[.*?\]\]\}\})'
matches = re.findall(pattern, text)
print(f"Regex found {len(matches)} matches")

for m in matches:
    try:
        data = json.loads(m)
        iat = data['protected']['iat']
        found_payloads[iat] = data
    except Exception as e:
        print("JSON parse error:", e)

print(f"Total unique payloads: {len(found_payloads)}")
for iat in sorted(found_payloads.keys()):
    vals = found_payloads[iat]['payload']['values']
    print(f"  iat={iat}, samples={len(vals)}")
