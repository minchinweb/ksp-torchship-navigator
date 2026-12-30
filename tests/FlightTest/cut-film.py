# Picks frames so that each part of the trip gets a set time, writes captions, and makes the GIF and an MP4.
import csv, os, subprocess, sys
S = sys.argv[1]; FPS = 12
rows = [r for r in csv.reader(open(S + '/film/frames.csv')) if len(r) == 7]
F = [dict(n=int(r[0]), real=float(r[1]), ut=float(r[2]), share=float(r[3]), step=r[4], warp=float(r[5]), view=r[6]) for r in rows]
begin = min(i for i, f in enumerate(F) if f['step'] == 'Planned'); start = min(i for i, f in enumerate(F) if f['share'] > 0)
over = min([i for i, f in enumerate(F) if i > start and f['step'] in ('Over', 'None')] or [len(F) - 1])
flip = min(i for i, f in enumerate(F) if i > start and f['step'] == 'End'); end = min(len(F) - 1, over + 25)
def ut(i, d):  # last frame at most d seconds of game time from frame i
    return max(j for j, f in enumerate(F) if f['ut'] <= F[i]['ut'] + d)
# from, to, seconds, evenly by game time?, caption
parts = [(max(0, begin - 20), begin, 1.6, 0, 'In orbit around the Mun. Pick Kerbin, press Plan'), (begin, min(begin + 45, start), 2.6, 0, 'The plan is ready in about a second'),
         (max(begin + 45, ut(start, -8)), ut(start, 8), 2.6, 0, 'The engines start by themselves'),
         (ut(start, 8), ut(flip, -14), 7.0, 1, 'Speeding up for half of the way'), (ut(flip, -14), ut(flip, 14), 3.4, 0, 'The flip'),
         (ut(flip, 14), ut(over, -12), 6.4, 1, 'Braking for the other half'), (ut(over, -12), end, 3.0, 0, 'Arriving in a 100 km orbit around Kerbin')]
pick = []
for a, b, secs, even, text in parts:
    n = max(1, round(secs * FPS))
    for k in range(n):
        x = k / max(1, n - 1)
        if even:
            want = F[a]['ut'] + x * (F[b]['ut'] - F[a]['ut']); i = min(range(a, b + 1), key=lambda j: abs(F[j]['ut'] - want))
        else: i = round(a + x * (b - a))
        pick.append((i, text))
    print(f"{text}: frames {a} to {b}, UT {F[a]['ut']:.0f} to {F[b]['ut']:.0f}, {secs} s")
with open(S + '/film/list.txt', 'w') as f:
    for i, _ in pick: f.write(f"file '{F[i]['n']:05d}.jpg'\nduration {1 / FPS:.5f}\n")
draw = []; t = 0
for a, b, secs, even, text in parts:
    n = max(1, round(secs * FPS)) / FPS
    draw.append(f"drawtext=fontfile='C\\:/Windows/Fonts/segoeuib.ttf':text='{text}':fontsize=30:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=12:x=(w-tw)/2+100:y=150:enable='between(t,{t:.3f},{t + n - 0.01:.3f})'"); t += n
print('length', round(t, 1), 's')
base = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', 'list.txt']; cwd = S + '/film'
subprocess.check_call(base + ['-vf', ','.join(draw) + f',fps={FPS},format=yuv420p', '-c:v', 'libx264', '-crf', '20', '-movflags', '+faststart', '../trip.mp4'], cwd=cwd)
subprocess.check_call(['ffmpeg', '-y', '-loglevel', 'error', '-i', '../trip.mp4', '-filter_complex',
    '[0]fps=10,scale=600:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=80:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle', '-loop', '0', '../trip.gif'], cwd=cwd)
for n in ('trip.mp4', 'trip.gif'): print(n, round(os.path.getsize(S + '/' + n) / 1e6, 1), 'MB')
