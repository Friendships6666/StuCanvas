#!/usr/bin/env python3
"""Encode the scene PNGs produced by stucanvas_ed25519_video."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import re
import subprocess
import wave

FPS = 24
RATE = 48000


def run(*args):
    subprocess.run([str(arg) for arg in args], check=True)


def ffmpeg(*args):
    run('ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error', '-y', *args)


def silence(wav, seconds):
    wav.writeframes(b'\0\0' * round(seconds * RATE))


def voice_line(line):
    for term, spoken in {
        'Ed25519': '艾德二五五一九', 'EdDSA': '艾德数字签名',
        'Edwards25519': '爱德华兹二五五一九', 'SHA 五一二': '哈希算法五一二',
    }.items():
        line = line.replace(term, spoken)
    return line


def prepare_audio(work, story):
    stamps = []
    frames = []
    with wave.open(str(work / 'narration.wav'), 'wb') as full:
        full.setparams((1, 2, RATE, 0, 'NONE', 'not compressed'))
        for index, fields in enumerate(story):
            start = full.tell()
            silence(full, 0.45)
            for sentence in re.findall(r'[^。？！]+[。？！]?', fields[4]):
                raw = work / 'line.wav'
                resampled = work / 'line48.wav'
                run('espeak-ng', '-v', 'cmn', '-s', 175, '-w', raw, voice_line(sentence))
                ffmpeg('-i', raw, '-ar', RATE, '-ac', 1, resampled)
                cue_start = full.tell()
                with wave.open(str(resampled), 'rb') as part:
                    full.writeframes(part.readframes(part.getnframes()))
                stamps.append((cue_start, full.tell(), sentence))
                silence(full, 0.12)
            frames.append(math.ceil((full.tell() - start + RATE * 0.65) * FPS / RATE))
            full.writeframes(b'\0\0' * (round(frames[-1] * RATE / FPS) - (full.tell() - start)))

    def stamp(sample):
        seconds, ms = divmod(round(sample * 1000 / RATE), 1000)
        minutes, seconds = divmod(seconds, 60)
        hours, minutes = divmod(minutes, 60)
        return f'{hours:02d}:{minutes:02d}:{seconds:02d},{ms:03d}'

    (work / 'subtitles.srt').write_text(''.join(
        f'{index}\n{stamp(a)} --> {stamp(b)}\n{text}\n\n'
        for index, (a, b, text) in enumerate(stamps, 1)), encoding='utf-8')
    return frames


def encode_shot(work, frame_root, index, frames):
    src = frame_root / str(index)
    if len(list(src.glob('frame-*.png'))) != 49:
        raise RuntimeError(f'Incomplete frame sequence: {src}')
    duration = frames / FPS
    print(f'Encoding shot {index + 1}: {duration:.2f}s', flush=True)
    ffmpeg('-threads', 2, '-framerate', 12, '-i', src / 'frame-%03d.png', '-an',
           '-filter_threads', 2, '-vf', f'fps={FPS},format=yuv420p,tpad=stop_mode=clone:stop_duration={duration}',
           '-frames:v', frames, '-c:v', 'libx264', '-threads', 6, '-preset', 'ultrafast', '-crf', 17,
           work / f'part-{index:02d}.mp4')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('story', type=Path)
    parser.add_argument('frames', type=Path)
    parser.add_argument('work', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    story = [line.split('\t') for line in args.story.read_text(encoding='utf-8').splitlines() if line]
    args.work.mkdir(parents=True, exist_ok=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lengths = prepare_audio(args.work, story)
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(lambda item: encode_shot(args.work, args.frames, *item), enumerate(lengths)))
    concat = args.work / 'segments.ffconcat'
    concat.write_text('ffconcat version 1.0\n' + ''.join(f'file part-{i:02d}.mp4\n' for i in range(len(story))))
    chapters = [';FFMETADATA1\n']
    pos = 0
    for row, n in zip(story, lengths):
        start_ms = round(pos * 1000 / FPS)
        end_ms = round((pos + n) * 1000 / FPS)
        chapters.append(f'[CHAPTER]\nTIMEBASE=1/1000\nSTART={start_ms}\nEND={end_ms}\ntitle={row[1]}\n')
        pos += n
    (args.work / 'chapters.txt').write_text(''.join(chapters), encoding='utf-8')
    ffmpeg('-f', 'concat', '-safe', 0, '-i', concat, '-i', args.work / 'narration.wav',
           '-i', args.work / 'subtitles.srt',
           '-map', '0:v:0', '-map', '1:a:0', '-map', '2:s:0', '-map_chapters', '-1',
           '-c:v', 'copy', '-af', 'loudnorm=I=-17:LRA=10:TP=-1.5', '-ar', RATE,
           '-c:a', 'aac', '-b:a', '128k', '-metadata:s:a:0', 'language=zho',
           '-c:s', 'mov_text', '-metadata:s:s:0', 'language=zho', '-disposition:s:0', '0',
           '-metadata', 'title=Ed25519: the case of the altered payment', '-movflags', '+faststart', args.output)


if __name__ == '__main__':
    main()
