"""Generate small original Gamebryo contact marks for the Win32 package."""
from math import cos, exp, sin, sqrt
from pathlib import Path
from struct import pack
import sys


def p(fmt, *values):
    return pack("<" + fmt, *values)


def string(text):
    return p("I", len(text)) + text.encode("ascii")


def pixel(kind, x, y):
    ripple = .06*sin(22*x + 5*y) + .04*sin(35*y - 3*x)
    grain = sin(119*x + 37*y)*sin(101*y - 25*x)
    if kind == "slash":
        v = (y + .06*sin(4*x) + .02*sin(17*x)) * 3.8
        u = 1.15*x
    else:
        u, v = 1.22*x, 1.38*y
    r = sqrt(u*u + v*v) + ripple + .04*grain
    alpha = min(1., max(0., (1.-r)*3.))
    if kind == "blunt":
        return (84+24*r, 24+18*r, 44+23*r, alpha*175), -.06*alpha
    rim = exp(-12*(r-.54)**2)
    return (52+88*rim+9*grain, 7+12*rim, 13+11*rim, 252*alpha), .23*rim-.45*alpha


def dds(kind, normal):
    # A8R8G8B8, a complete mip chain, normal-map alpha is specular.
    n = 128
    out = bytearray(b"DDS " + p("31I", 124, 0x2100f, n, n, 4*n, 0, 8, *([0]*11),
        32, 0x41, 0, 32, 0xff0000, 0xff00, 0xff, 0xff000000, 0x401008, 0, 0, 0, 0))
    def sample(i, j):
        return pixel(kind, (2*i+1)/128-1, (2*j+1)/128-1)
    level = []
    for j in range(n):
        for i in range(n):
            (r, g, b, a), _ = sample(i, j)
            if normal:
                x = 4*(sample(i-1, j)[1] - sample(i+1, j)[1])
                y = 4*(sample(i, j+1)[1] - sample(i, j-1)[1])
                t = 127/sqrt(1+x*x+y*y)
                r, g, b, a = 128+x*t, 128+y*t, 128+t, a*.18
            level.append(tuple(round(c) for c in (b, g, r, a)))
    while n:
        out.extend(c for rgba in level for c in rgba)
        level = [tuple(sum(ch)//4 for ch in zip(level[i], level[i+1],
                 level[i+n], level[i+n+1])) for y in range(0, n-1, 2)
                 for i in range(y*n, y*n+n, 2)]
        n //= 2
    return out


def geometry(kind):
    # A shallow curved patch in the bone's local tangent frame.
    w, h = {"slash": (5., 2.5), "entry": (1.7, 1.7), "blunt": (3.9, 3.6)}[kind]
    points, uv, faces = [], [], []
    for j in range(9):
        for i in range(9):
            x, y = w*(i-4)/4, h*(j-4)/4
            points.append(p("3f", x, y, .20-.034*(x*x+y*y)))
            uv.append(p("2f", i/8, 1-j/8))
            if i and j:
                k = j*9+i
                faces.append(p("6H", k-10, k-9, k, k-10, k, k-1))
    n = len(points)
    data = p("IHBBB", 0, n, 0, 0, 1) + b"".join(points) + p("HB", 0x1001, 1)
    for axis in [(0, 0, 1), (1, 0, 0), (0, -1, 0)]:
        data += p("3f", *axis)*n
    data += p("4fB", 0, 0, 0, sqrt(w*w+h*h+4), 0) + b"".join(uv)
    data += p("HiHIB", 0x4000, -1, 128, 384, 1)
    return data + b"".join(faces) + p("H", 0)


def nif(kind):
    types = ("NiNode", "NiTriShape", "BSShaderPPLightingProperty", "BSShaderTextureSet",
             "NiMaterialProperty", "NiAlphaProperty", "NiTriShapeData")
    names = ("Impact", "ContactPatch")
    identity = p("I13f", 0x8000e, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1)
    prop = p("iii", -1, 0, -1)
    prefix = "textures\\fnvvr\\wound\\" + kind + "0"
    blocks = [
        p("iii", 0, 0, -1) + identity + p("5i", 0, -1, 1, 1, 0),
        p("iii", 1, 0, -1) + identity + p("9iB", 3, 2, 4, 5, -1, 6, -1, 0, 0, 0),
        prop + p("HIIIfII4f", 1, 1, 0x80000001, 1, 1, 3, 3, 0, 0, 4, 1),
        p("I", 6) + string(prefix+"_d.dds") + string(prefix+"_n.dds") + bytes(16),
        prop + p("9f", .27, .23, .22, 0, 0, 0, 24, 1, 1),
        prop + p("HB", 0xed, 0),
        geometry(kind)]
    assert [len(b) for b in blocks[:3]] == [88, 105, 54]
    head = b"Gamebryo File Format, Version 20.2.0.7\n" + p("IBIII", 0x14020007, 1, 11, 7, 34)
    for field in (b"FNVVR", b"", b"VR"):
        head += p("B", len(field)+1) + field + b"\0"
    head += p("H", 7) + b"".join(map(string, types)) + p("7H", *range(7))
    head += p("7I", *map(len, blocks)) + p("II", 2, max(map(len, names)))
    return head + b"".join(map(string, names)) + p("I", 0) + b"".join(blocks) + p("II", 1, 0)


def generate(root):
    mesh = root/"meshes"/"fnvvr"/"wound"
    texture = root/"textures"/"fnvvr"/"wound"
    for folder in (mesh, texture):
        folder.mkdir(parents=True, exist_ok=True)
    for kind in ("entry", "blunt", "slash"):
        (mesh/(kind+"0.nif")).write_bytes(nif(kind))
        for suffix in ("d", "n"):
            (texture/(kind+"0_"+suffix+".dds")).write_bytes(dds(kind, suffix == "n"))


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
