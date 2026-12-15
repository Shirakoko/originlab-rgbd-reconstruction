"""Shared FFmpeg encoder and reference-decoder helper for fixtures."""

import subprocess


def ffmpeg(*args, stdin=None) -> bytes:
    try:
        import imageio_ffmpeg
    except ImportError as exc:
        raise ImportError("Synthetic media generation requires requirements-dev.txt") from exc
    result = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-hide_banner", "-loglevel", "error",
                             *map(str, args)], input=stdin, capture_output=True)
    if result.returncode:
        raise RuntimeError(f"Fixture FFmpeg failed ({result.returncode}): {result.stderr.decode(errors='replace').strip()}")
    return result.stdout
