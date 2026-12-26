"""Small dependency-free declaration reader for StuCanvas' exported C++23 namespaces."""

import re
from pathlib import Path

# Keep original source offsets for diagnostics. Ignore comments but keep string literals.
TOKEN = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|\w+|::|[^\s]', re.DOTALL)
TYPE = re.compile(r"(?:template\s*<[^>]+>\s*)?(enum class|struct|class)\s+(\w+)")
PAIR = {"(": ")", "{": "}", "[": "]"}


def declarations(path: Path, root: Path):
    source = path.read_text(encoding="utf-8")
    source = TOKEN.sub(
        lambda m: re.sub(r"[^\n]", " ", m[0]) if m[0].startswith(("//", "/*")) else m[0], source
    )
    tokens = list(TOKEN.finditer(source))
    words = [t[0] for t in tokens]
    stack = []
    end = {}
    for i, word in enumerate(words):
        if word in PAIR:
            stack.append(i)
        elif stack and PAIR[words[stack[-1]]] == word:
            end[stack.pop()] = i

    def text(a, b):
        return " ".join(source[tokens[a].start() : tokens[b - 1].end()].split()) if a < b else ""

    result = []

    def scope(i, stop, ns, owner=None):
        public = not owner or owner["type"] == "struct"
        while i < stop:
            if words[i] == ";":
                i += 1
                continue
            if words[i] in ("public", "private", "protected") and words[i + 1] == ":":
                public = words[i] == "public"
                i += 2
                continue
            start = i
            paren = body = None
            while i < stop and words[i] != ";":
                word = words[i]
                if word == "(" and paren is None and words[start : start + 3] != ["std", "::", "function"]:
                    paren = i
                if word == "{" and (
                    paren is not None or TYPE.match(text(start, i)) or words[start] == "namespace"
                ):
                    body = i
                    break
                i = end.get(i, i) + 1
            decl = text(start, i)
            i = end.get(i, i) + 1
            if (
                not public
                or not decl
                or decl.startswith("friend ")
                or "= delete" in decl
                or "designatedInitOnly" in decl
            ):
                continue
            if decl.startswith("namespace "):
                if body and decl != "namespace detail":
                    scope(body + 1, end[body], ns + "::" + decl.split()[1])
                continue

            def add(kind, name, offset=start, **extra):
                prefix = owner["qualified"] if owner else ns
                item = dict(
                    type=kind,
                    name=name,
                    qualified=prefix + "::" + name,
                    file=str(path.relative_to(root)),
                    line=source.count("\n", 0, tokens[offset].start()) + 1,
                    **extra,
                )
                result.append(item)
                return item

            match = TYPE.match(decl)
            if match:
                if not body:
                    continue
                kind, name = match.groups()
                if kind == "enum class":
                    add(
                        "enum",
                        name,
                        values=[v.strip() for v in text(body + 1, end[body]).split(",") if v.strip()],
                    )
                else:
                    scope(body + 1, end[body], ns, add(kind, name, fields=[], methods=[]))
            elif decl.startswith("using "):
                name = decl.split("=", 1)[0][6:].strip().split("::")[-1]
                add("alias", name, signature=decl + ";")
            elif paren is not None:
                name = words[paren - 1]
                if words[paren - 2] == "~":
                    name = "~" + name
                if "operator" in words[start:paren]:
                    name = text(words.index("operator", start, paren), paren)
                    if name == "operator" and words[end[paren] + 1] == "(":
                        name = "operator()"
                signature = re.sub(r"\s+:\s+.*$", "", decl).replace("[[nodiscard]] ", "") + ";"
                method = add("function", name, signature=signature, fbip="(this " in signature)
                if owner:
                    owner["methods"].append(method)
            elif owner:
                owner["fields"].append(decl + ";")
                field = re.search(r"(\w+)\s*$", re.split(r"[{=]", decl, maxsplit=1)[0])
                if field:
                    add("field", field[1], signature=decl + ";")

    for i, w in enumerate(words):
        if w == "export" and words[i + 1] == "namespace":
            brace = words.index("{", i + 2)
            scope(brace + 1, end[brace], text(i + 2, brace))
    return result
