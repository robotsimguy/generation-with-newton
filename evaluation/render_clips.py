"""RTX replay of final Newton trajectories."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
import time

os.environ["NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED"] = "1"
import imageio_ffmpeg as ff
import numpy as np
import ovrtx
import ovstage
from PIL import Image, ImageDraw, ImageFont

NAMES = {
    "short-prompt": "Short prompt",
    "longer-prompt": "Longer prompt",
    "complete-pipeline": "Complete pipeline",
}
FONTS = Path("/usr/share/fonts/truetype/dejavu")


@contextmanager
def attach(renderer, path):
    s = ovstage.Stage("desk_r3_" + str(time.time_ns()))
    renderer.attach_ovstage(s)
    try:
        ovstage.population.open_usd(s, path, ordinal=1)
        s.advance_write_floor(1, ovstage.Scope.ALL).wait()
        yield s
    finally:
        renderer.detach_ovstage()
        s.destroy()


def pixels(renderer, ordinal):
    result = renderer.step(
        render_products={"/Capture/Product"}, ordinal=ordinal, delta_time=0.1
    )
    im = None
    for product in result.values():
        for frame in product.frames:
            var = next(
                v for k, v in frame.render_vars.items() if str(k).endswith("Color")
            ).map(device=ovrtx.Device.CPU)
            im = np.from_dlpack(var).copy()[:, :, :3].copy()
            var.unmap()
    if im is None:
        raise RuntimeError("No camera frame")
    return im


def annotation(p, clip, seconds):
    image = Image.fromarray(p)
    frame = Image.new("RGB", (768, 564), "#102436")
    frame.paste(image, (0, 46))
    draw = ImageDraw.Draw(frame)
    clock = f" · {seconds:.2f} s solver time" if seconds is not None else ""
    for y, size, bold, text in (
        (4, 16, True, f"{NAMES[clip['method']]} · {clip['name']}"),
        (25, 13, False, "Round 3 · " + clip["caption"] + clock),
        (532, 14, False, clip["detail"]),
    ):
        file = FONTS / ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")
        font = ImageFont.truetype(str(file), size)
        while font.getlength(text) > 746 and size > 10:
            size -= 1
            font = ImageFont.truetype(str(file), size)
        draw.text((11, y), text, font=font, fill="#e5f1fa")
    return frame


@contextmanager
def encoder(path):
    temp = path.with_suffix(".partial.mp4")
    cmd = [
        ff.get_ffmpeg_exe(),
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "768x564",
        "-r",
        "10",
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "2",
        "-preset",
        "veryfast",
        "-crf",
        "17",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(temp),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    try:
        yield proc.stdin
    finally:
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError("ffmpeg failed")
    temp.replace(path)


def transforms(renderer, clip, tape):
    grasp = clip["kind"] == "grasp"
    names = tape["paths"][:]
    if grasp:
        names.extend(
            ["/Bench/Franka/Palm", "/Bench/Franka/Left", "/Bench/Franka/Right"]
        )
        frames = [tape["states"][str(i)]["poses"] for i in range(0, 300, 10)]
        seconds = [i / 100 for i in range(0, 300, 10)]
        reference = tape["states"]["195"]["poses"]
    else:
        frames, seconds, reference = tape["frames"], tape["seconds"], tape["base"]
    data = np.full((len(names), 4, 4), np.nan, dtype="d")
    with attach(renderer, clip["stage"]) as s, ovstage.PathDictionary(s) as pd:
        token = pd.intern_token("omni:xform")
        ids = pd.create_path_list_from_strings(names)
        with s.query_from_path_list(ids) as q:
            with s.read_attributes(q, [token], ovstage.OrdinalRange.latest(1)) as read:
                while (g := read.fetch_next()) is not None:
                    col = g.columns[0]
                    transforms = np.from_dlpack(col.dlpack(0)).reshape(-1, 4, 4)
                    for i in range(g.prim_count):
                        data[g.prim_index(i)] = transforms[col.data_row_index(i)]
                    del transforms, col
                    s.release_group(g)
            assert np.isfinite(data).all(), names
            base = np.linalg.inv(np.asarray(reference)) @ data.transpose(0, 2, 1)
            dtype = ovstage.numpy_to_dldatatype(data.dtype, lanes=16)
            for i in range(-5, len(frames)):
                n = max(0, i)
                ordinal = i + 8
                data[:] = (np.asarray(frames[n]) @ base).transpose(0, 2, 1)
                tensor = ovstage.make_dltensor(
                    data, dtype=dtype, shape=[len(names)], ndim=1
                )
                s.write_attribute(
                    q, token, ordinal=ordinal, tensors=tensor, is_array=False
                ).wait()
                s.advance_write_floor(ordinal, ovstage.Scope.ALL).wait()
                im = pixels(renderer, ordinal)
                if i >= 0:
                    yield annotation(im, clip, seconds[n])
        pd.destroy_path_list(ids)


def clip_frames(renderer, clip):
    if clip["kind"] in ("grasp", "transform"):
        yield from transforms(
            renderer, clip, json.loads(Path(clip["tape"]).read_text())
        )
    elif clip["kind"] == "frames":
        for stage, t in zip(clip["stages"], clip["seconds"]):
            with attach(renderer, stage) as s:
                for i in range(2, 4):
                    s.advance_write_floor(i, ovstage.Scope.ALL).wait()
                    im = pixels(renderer, i)
                yield annotation(im, clip, t)
    else:
        with attach(renderer, clip["stage"]) as s:
            for i in range(2, 8):
                s.advance_write_floor(i, ovstage.Scope.ALL).wait()
                image = pixels(renderer, i)
            show = annotation(image, clip, None)
            for _ in range(16):
                yield show


def main():
    manifest = Path(sys.argv[1])
    out = Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    renderer = ovrtx.Renderer()
    for clip in json.loads(manifest.read_text()):
        file = out / (clip["id"] + ".mp4")
        if file.exists() and file.stat().st_size > 1000:
            continue
        count = 0
        try:
            with encoder(file) as pipe:
                for frame in clip_frames(renderer, clip):
                    pipe.write(frame.tobytes())
                    count += 1
                    if count in (2, 20):
                        frame.save(
                            out / f"{clip['id']}-frame{count:02d}.jpg", quality=88
                        )
            print(
                "CAPTURE", clip["method"], clip["id"], count, clip["kind"], flush=True
            )
        except Exception as exc:
            print("RENDER_ERROR", clip["id"], repr(exc), flush=True)
    renderer.destroy()


if __name__ == "__main__":
    main()
