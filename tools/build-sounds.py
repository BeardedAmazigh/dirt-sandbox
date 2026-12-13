# Build the game's sounds (public/sounds) from CC0 Freesound recordings: seamless loops and trimmed one-shots, mono MP3.
# Usage: put each recording's HQ preview in raw/<freesound id>.mp3 (see public/sounds/CREDITS.txt), make an out/ folder,
# run this from their parent folder (needs ffmpeg and numpy), then copy out/* to public/sounds/.
import subprocess, json, numpy as np, os
SR = 44100
RAW = 'raw/'
OUT = 'out/'; man = {}
def load(p, ss, t, af=None):
    cmd = ['ffmpeg', '-v', 'quiet', '-ss', str(ss), '-t', str(t), '-i', p] + (['-af', af] if af else []) + ['-ac', '1', '-ar', str(SR), '-f', 'f32le', '-']
    return np.frombuffer(subprocess.run(cmd, capture_output=True).stdout, dtype=np.float32).copy()
def save(name, y, kbps=96):
    p = OUT + name + '.mp3'
    subprocess.run(['ffmpeg', '-v', 'quiet', '-y', '-f', 'f32le', '-ar', str(SR), '-ac', '1', '-i', '-', '-b:a', f'{kbps}k', p], input=y.astype(np.float32).tobytes())
    return os.path.getsize(p)
def rms_db(y): return 20 * np.log10(np.sqrt((y ** 2).mean()) + 1e-12)
def loop(name, src, ss, dur, xf=0.4, af=None, db=-20, kbps=96):
    x = load(src, ss, dur + xf, af)
    L = int(dur * SR); X = int(xf * SR); x = x[:L + X]
    t = np.linspace(0, np.pi / 2, X)
    y = x[:L].copy()
    # Crossfade the run-on past the end into the start (equal power), so y[L-1] -> y[0] is seamless.
    y[:X] = x[:X] * np.sin(t) + x[L:L + X] * np.cos(t)
    y *= 10 ** ((db - rms_db(y)) / 20)
    m = int(0.05 * SR)
    pad = np.concatenate([y[-m:], y, y[:m]])
    pk = np.abs(pad).max()
    if pk > 0.98: pad *= 0.98 / pk
    size = save(name, pad, kbps)
    man[name] = {'loop': [m / SR, (m + L) / SR]}
    print(f'{name:12} loop {dur:5.1f}s  {rms_db(pad):6.1f} dB  {size/1024:6.0f} KB')
def shot(name, src, ss, dur, fi=0.004, fo=0.08, af=None, peak=-3, kbps=96):
    x = load(src, ss, dur, af)
    n = len(x); a = int(fi * SR); b = int(fo * SR)
    x[:a] *= np.linspace(0, 1, a); x[n - b:] *= np.linspace(1, 0, b) ** 2
    x *= 10 ** (peak / 20) / (np.abs(x).max() + 1e-9)
    size = save(name, x, kbps)
    man[name] = {}
    print(f'{name:12} shot {dur:5.2f}s  {rms_db(x):6.1f} dB  {size/1024:6.0f} KB')

R = lambda i: RAW + f'{i}.mp3'
# Engines: a steady diesel idle and an excavator working hard (between the reversing beeps, beeper notched out).
loop('idle', R(565597), 3.0, 8.0)                                    # diesel idle, firing ~43 Hz
loop('idle_deep', R(637883), 10.0, 8.0)                              # big tractor idle, firing ~28 Hz
loop('work', R(528629), 41.0, 4.6, xf=0.3, af='bandreject=f=2500:width_type=h:w=500,bandreject=f=5000:width_type=h:w=600')  # excavator under load, ~79 Hz
loop('truck_idle', R(128160), 4.0, 8.0)                              # diesel truck idling
# Hydraulics: the pump whine of a working excavator, engine filtered out.
loop('hyd', R(125961), 75.0, 6.0, af='highpass=f=600,highpass=f=600,lowpass=f=6000')
loop('bedhyd', R(872390), 64.0, 8.0, af='highpass=f=150')            # dump body pump while it moves
# Earth.
loop('dig', R(606943), 5.2, 5.0, af='highpass=f=280,highpass=f=280,bandreject=f=1350:width_type=h:w=450')  # bucket in sand and stones
loop('pour', R(872390), 25.0, 8.0, af='highpass=f=180')              # dirt sliding off a tipping body
# Surroundings.
loop('river', R(608141), 2.0, 20.0, xf=1.5, kbps=80)
loop('meadow', R(692048), 10.0, 30.0, xf=2.0, kbps=64)
loop('beep', R(197166), 0.0, 0.64, xf=0.01, db=-18)
# One-shots.
for k, s in enumerate([0.27, 1.6, 3.66]): shot(f'scoop{k}', R(353907), s, 0.8, af='highpass=f=90')
for k, s in enumerate([2.82, 4.0, 6.28, 7.38]): shot(f'scoop{k + 3}', R(503672), s, 0.6, af='highpass=f=90')
for k, s in enumerate([34.8, 52.22, 89.08, 97.64]): shot(f'stone{k}', R(125961), s, 0.7, af='highpass=f=200,highpass=f=200')
shot('rubble', R(336023), 0.6, 4.2, fo=0.8)
shot('splash0', R(545823), 0.24, 1.3, fo=0.4)
shot('splash1', R(752270), 4.95, 1.1, fo=0.4)
shot('splash2', R(752270), 2.84, 1.0, fo=0.4)
shot('air', R(457294), 6.2, 3.2, fo=1.0)
# Metal: clanks for track shoes (low-passed and pitched down in the game), a heavy thud for buckets and feet.
for k, t in enumerate([0.64, 2.70, 4.16, 7.08, 8.77, 11.27]): shot(f'clank{k}', R(545547), t, 0.45, fo=0.15, af='lowpass=f=5000')
shot('slam', R(640204), 0.14, 0.6, fo=0.2)
shot('bodyfall', R(504626), 0.38, 1.2, fo=0.4)
shot('clod', R(319222), 0.25, 0.9, fo=0.3)
json.dump(man, open(OUT + 'sounds.json', 'w'), indent=1)
