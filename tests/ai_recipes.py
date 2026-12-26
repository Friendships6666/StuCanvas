"""Generate one compile-only translation unit from the examples returned by ai_api.py."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ai_api import RECIPES


def generate():
    yield "#include <array>\nimport stucanvas;"
    for item in RECIPES:
        code = item["recipe"].removeprefix("#include <array>\n").removeprefix("import stucanvas;\n")
        head, body = code.split("int main() {")
        yield f'#line 1 "{item["id"]}"\nnamespace example_{item["id"]} {{\n{head}int run() {{{body[:-1]}\nreturn 0;\n}}\n}}'


if __name__ == "__main__":
    Path(sys.argv[1]).write_text("\n".join(generate()) + "\n", encoding="utf-8")
