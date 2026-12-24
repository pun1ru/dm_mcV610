"""Restore the gimbal ArmClang port only over known CubeH7 templates."""
from hashlib import sha256
from pathlib import Path
from shutil import copyfile

HERE = Path(__file__).resolve().parent
PORT = HERE.parents[1] / 'Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F'
CUBE_H7 = {
    'port.c': 'b2e7d040120b0a03801f159d178923a06c74fc64b783a1e5dba50c18cdece746',
    'portmacro.h': 'f529e4dbf67bf5f08de4bf216cda7669f0e89a3c3facbc49f971d25c9656c61c',
}


def normalized(path):
    return path.read_bytes().replace(b'\r\n', b'\n')


def main():
    changes = []
    for name, digest in CUBE_H7.items():
        src, dst = HERE / (name + '.in'), PORT / name
        current = normalized(dst)
        if current == normalized(src):
            continue
        if sha256(current).hexdigest() != digest:
            raise SystemExit(f'Unknown FreeRTOS port, review before replacing: {dst}')
        changes.append((src, dst))
    for src, dst in changes:
        copyfile(src, dst)
        print(f'Restored AC6 {dst.name}')


if __name__ == '__main__':
    main()
