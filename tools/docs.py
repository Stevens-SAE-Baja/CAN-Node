"""
Generate the searchable docs page for the CAN node kit: build/docs/index.html, one self-contained offline file.

Sources: the doc comments in the headers (node_api.h, sim.h, drivers/<name>/<name>.h), GUIDE.md and the example apps.
Used by ./node docs and ./node check. Python 3 standard library only.
"""
import sys

sys.dont_write_bytecode = True

import html
import json
import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
DEFAULT_ROOT = TOOLS_DIR.parent
SECTIONS = {"api": "API reference", "drivers": "Drivers", "simulator": "Simulator"}
HOOK_FILES = ["app.c", "*.h", "app.cmake", "sim_inputs.c"]      # source files shown on an example page
GROUP_ID = re.compile(r"^[a-z0-9][a-z0-9-]*$")
C_KEYWORDS = {"auto", "break", "case", "const", "continue", "default", "do", "else", "enum", "extern", "for", "goto",
              "if", "inline", "register", "return", "sizeof", "static", "struct", "switch", "typedef", "union",
              "volatile", "while", "true", "false", "NULL", "__attribute__"}
C_TYPES = {"void", "bool", "char", "int", "short", "long", "float", "double", "signed", "unsigned", "size_t",
           "ssize_t", "int8_t", "int16_t", "int32_t", "int64_t", "uint8_t", "uint16_t", "uint32_t", "uint64_t",
           "intptr_t", "uintptr_t", "FILE"}
C_TOKEN = re.compile(r"""(?P<com>/\*.*?\*/|//[^\n]*)
    |(?P<str>"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])+')
    |(?P<pp>^[ \t]*\#[ \t]*(?:include[ \t]*<[^>\n]*>|[A-Za-z_]+))
    |(?P<num>\b(?:0[xX][0-9a-fA-F]+|(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)[uUlLfF]*\b)
    |(?P<id>[A-Za-z_]\w*)""", re.S | re.M | re.X)
IDENT = re.compile(r"(?<![&#\w])[A-Za-z_]\w*")


# ---------------------------------------------------------------------------------------------------------------------
# small helpers

def esc(s):
    return html.escape(s, quote=False)


def attr(s):
    return html.escape(s, quote=True)


def slug_id(name):
    """An id of [a-z0-9-] only: node_i2c_begin -> node-i2c-begin."""
    return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")


def gh_slug(title):
    """The GitHub anchor of a heading."""
    t = re.sub(r"`|\*\*", "", title).strip().lower()
    return re.sub(r"[^\w\- ]", "", t).replace(" ", "-")


def line_of(text, pos):
    return text.count("\n", 0, pos) + 1


def strip_comments(code):
    """Replace comments by a space each (newlines stay), leave strings alone."""
    out, i, n = [], 0, len(code)
    while i < n:
        if code.startswith("/*", i):
            j = code.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append(" " + "\n" * code.count("\n", i, j))
            i = j
        elif code.startswith("//", i):
            j = code.find("\n", i)
            i = n if j < 0 else j
        elif code[i] == '"':
            j = i + 1
            while j < n and code[j] != '"' and code[j] != "\n":
                j += 2 if code[j] == "\\" else 1
            out.append(code[i:j + 1])
            i = j + 1
        else:
            out.append(code[i])
            i += 1
    return "".join(out)


def plain_text(md):
    """Markdown or doc text as plain words, for the search index."""
    t = re.sub(r"```\w*", " ", md)
    t = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", t)
    t = t.replace("**", "").replace("`", "").replace("\\|", "|")
    t = re.sub(r"^\s*\|?\s*:?-{3,}.*$", " ", t, flags=re.M)
    t = t.replace("|", " ")
    return re.sub(r"\s+", " ", t).strip()


# ---------------------------------------------------------------------------------------------------------------------
# doc comments

def parse_doc(raw, line, path, problems):
    """Parse one /** ... */ comment. line is its first line in the file."""
    body = raw[3:-2]
    trailing = body.startswith("<")
    if trailing:
        body = body[1:]
    lines = []
    for k, ln in enumerate(body.split("\n")):
        if k == 0:
            s = ln.strip()
        else:
            m = re.match(r"[ \t]*\*(?!/) ?", ln)
            s = (ln[m.end():] if m else ln).rstrip()
        lines.append((line + k, s.rstrip()))
    while lines and not lines[0][1]:
        lines.pop(0)
    while lines and not lines[-1][1]:
        lines.pop()
    d = {"line": line, "trailing": trailing, "special": None, "text": [], "params": [], "ret": None, "notes": [],
         "codes": [], "see": [], "gid": None, "title": None}
    cur, in_code, seen_tag = None, None, False

    def tagfail(n, msg):
        problems.append(f"{path}:{n}: {msg}")

    for n, s in lines:
        if in_code is not None:
            if s.strip().startswith("@endcode"):
                d["codes"].append({"line": in_code[0], "code": "\n".join(in_code[1]), "inline": not seen_tag})
                if not seen_tag:
                    d["text"] += ["```c"] + in_code[1] + ["```"]
                in_code = None
            else:
                in_code[1].append(s)
            continue
        st = s.strip()
        if st in ("@{", "@}"):
            if st == "@}":
                d["special"] = "end"
            continue
        m = re.match(r"@(\w+)(\[[^\]]*\])?\s*(.*)$", st)
        if not m:
            if cur is not None and st:
                cur[0][cur[1]] = (cur[0][cur[1]] + " " + st).strip()
                continue
            cur = None
            d["text"].append(s)
            continue
        tag, rest = m.group(1), m.group(3)
        if tag == "code":
            in_code = (n + 1, [])
            cur = None
        elif tag == "endcode":
            tagfail(n, "@endcode without @code")
        elif tag == "param":
            pm = re.match(r"(\.\.\.|\w+)\s*(.*)$", rest)
            if not pm:
                tagfail(n, "@param needs a parameter name")
                continue
            p = {"name": pm.group(1), "dir": (m.group(2) or "")[1:-1], "text": pm.group(2), "line": n}
            d["params"].append(p)
            cur, seen_tag = (p, "text"), True
        elif tag in ("return", "returns"):
            if d["ret"] is not None:
                tagfail(n, "@return given twice")
            d["ret"] = {"text": rest, "line": n}
            cur, seen_tag = (d["ret"], "text"), True
        elif tag == "note":
            nt = {"text": rest, "line": n}
            d["notes"].append(nt)
            cur, seen_tag = (nt, "text"), True
        elif tag == "see":
            sv = {"text": rest, "line": n}
            d["see"].append(sv)
            cur, seen_tag = (sv, "text"), True
        elif tag == "file":
            d["special"] = "file"
            if rest and not re.match(r"[\w./-]+\.h$", rest):
                d["text"].append(rest)
        elif tag == "defgroup":
            gm = re.match(r"(\S+)\s+(.+)$", rest)
            d["special"] = "defgroup"
            if not gm:
                tagfail(n, "@defgroup needs an id and a title: @defgroup i2c I2C bus (header J5)")
            else:
                d["gid"], d["title"] = gm.group(1), gm.group(2).strip()
        else:
            tagfail(n, f"unknown tag @{tag}: use only @param @return @note @code @see (and @file @defgroup @{{ @}})")
    if in_code is not None:
        tagfail(in_code[0], "@code without @endcode")
    d["see"] = [{"line": s["line"], "names": [x for x in re.split(r"[,\s]+", s["text"]) if x]} for s in d["see"]]
    return d


def split_summary(lines):
    """First paragraph as one line, and the lines after it."""
    i = 0
    while i < len(lines) and not lines[i].strip():
        i += 1
    first = []
    while i < len(lines) and lines[i].strip() and not lines[i].startswith("```"):
        first.append(lines[i].strip())
        i += 1
    return " ".join(first), lines[i:]


# ---------------------------------------------------------------------------------------------------------------------
# header parser

def find_decl_end(text, i):
    """End (exclusive) of the C declaration that starts at i: a ; at depth 0, or the } of a function body."""
    n, depth, paren, open_pos = len(text), 0, 0, 0
    start = i
    while i < n:
        c = text[i]
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            i = n if j < 0 else j + 2
            continue
        if text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
            continue
        if c in "\"'":
            j = i + 1
            while j < n and text[j] != c and text[j] != "\n":
                j += 2 if text[j] == "\\" else 1
            i = j + 1
            continue
        if c == "(":
            paren += 1
        elif c == ")":
            paren -= 1
        elif c == "{":
            if depth == 0:
                open_pos = i
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                before = strip_comments(text[start:open_pos])
                if "(" in before and "=" not in before and not re.match(r"\s*(typedef|struct|union|enum)\b", before):
                    return i + 1
        elif c == ";" and depth == 0 and paren == 0:
            return i + 1
        i += 1
    return n


def match_brace(text, i):
    """Index of the } that closes the { at i."""
    n, depth = len(text), 0
    while i < n:
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            i = n if j < 0 else j + 2
            continue
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return n - 1


def strip_docs(raw):
    """The declaration as written, without doc comments; plain comments stay. A line that only held one goes."""
    out = []
    for ln in raw.split("\n"):
        new = re.sub(r"/\*\*(?!/).*?\*/", "", ln).rstrip()
        if new or not ln.strip():
            out.append(new)
    text = "\n".join(out)
    text = re.sub(r"[ \t]*/\*\*(?!/).*?\*/[ \t]*\n?", "", text, flags=re.S)
    return text.strip("\n")


def split_members(body, sep, path, line0, problems):
    """Split a struct or enum body at sep (depth 0). Each member gets the doc comment after it or the one before."""
    members, buf, pending, i, n, depth = [], "", None, 0, len(body), 0

    def finish():
        nonlocal buf, pending
        if buf.strip():
            members.append({"text": " ".join(buf.split()), "doc": pending, "line": line0 + body.count("\n", 0, i)})
            pending = None
        buf = ""

    while i < n:
        if body.startswith("/*", i):
            j = body.find("*/", i + 2)
            j = n if j < 0 else j + 2
            raw = body[i:j]
            if raw.startswith("/**") and not raw.startswith("/**/"):
                d = parse_doc(raw, line0 + body.count("\n", 0, i), path, problems)
                text = " ".join(x.strip() for x in d["text"] if x.strip())
                if d["trailing"]:
                    if buf.strip():
                        finish()
                    if members and members[-1]["doc"] is None:
                        members[-1]["doc"] = text
                else:
                    pending = text
            i = j
            continue
        c = body[i]
        if c in "({":
            depth += 1
        elif c in ")}":
            depth -= 1
        if c == sep and depth == 0:
            i += 1
            finish()
            continue
        buf += c
        i += 1
    finish()
    return members


def parse_members(kind, body, path, line0, problems):
    out = []
    if kind == "enum":
        prev = -1
        for m in split_members(body, ",", path, line0, problems):
            em = re.match(r"(\w+)\s*(?:=\s*(.*))?$", m["text"])
            if not em:
                problems.append(f"{path}:{m['line']}: cannot read enum value '{m['text']}'")
                continue
            val = em.group(2)
            if val is not None:
                try:
                    prev = int(val.strip(), 0)
                except ValueError:
                    prev = None
            else:
                prev = None if prev is None else prev + 1
                val = "" if prev is None else str(prev)
            out.append({"name": em.group(1), "type": val.strip(), "doc": m["doc"], "line": m["line"]})
    else:
        for m in split_members(body, ";", path, line0, problems):
            fp = re.search(r"\(\s*\*\s*(\w+)\s*\)", m["text"])
            if fp:
                out.append({"name": fp.group(1), "type": re.sub(r"\(\s*\*\s*\w+\s*\)", "(*)", m["text"]),
                            "doc": m["doc"], "line": m["line"]})
                continue
            sm = re.match(r"(.*?)\b(\w+)\s*((?:\[[^\]]*\]\s*)*)(:\s*\d+)?$", m["text"])
            if not sm or not sm.group(1).strip():
                problems.append(f"{path}:{m['line']}: cannot read struct member '{m['text']}'")
                continue
            typ = (sm.group(1) + sm.group(3) + (sm.group(4) or "")).strip()
            out.append({"name": sm.group(2), "type": typ, "doc": m["doc"], "line": m["line"]})
    return out


def func_info(flat):
    """(name, return type, [parameter names]) of a function prototype given on one line, or None."""
    flat = re.sub(r"__attribute__\s*\(\(.*?\)\)", "", flat)
    m = re.search(r"\b(\w+)\s*\(", flat)
    if not m:
        return None
    depth, j, params, cur = 1, m.end(), [], ""
    while j < len(flat):
        c = flat[j]
        depth += (c == "(") - (c == ")")
        if depth == 0:
            break
        if c == "," and depth == 1:
            params.append(cur.strip())
            cur = ""
        else:
            cur += c
        j += 1
    if cur.strip():
        params.append(cur.strip())
    names = []
    for p in params:
        if p == "void" and len(params) == 1:
            continue
        if p == "...":
            names.append("...")
            continue
        fm = re.search(r"\(\s*\*\s*(\w+)", p)
        if fm:
            names.append(fm.group(1))
            continue
        p2 = re.sub(r"\[[^\]]*\]", "", p).strip()
        pm = re.search(r"(\w+)\s*$", p2)
        names.append(pm.group(1) if pm and len(p2.split()) > 1 else None)
    ret = re.sub(r"\b(static|inline|extern)\b", "", flat[:m.start()]).strip()
    return m.group(1), ret, names, params


def parse_header(path, root, problems):
    """Parse one header: {'summary', 'intro', 'groups': [...], 'items': [...]}."""
    rel = str(path.relative_to(root))
    text = path.read_text()
    n, i = len(text), 0
    res = {"path": rel, "summary": "", "intro": [], "groups": [], "items": []}
    pending, cur_group, last_ifndef = None, None, None
    while i < n:
        c = text[i]
        if c.isspace():
            i += 1
            continue
        if text.startswith("/*", i):
            j = text.find("*/", i + 2)
            if j < 0:
                problems.append(f"{rel}:{line_of(text, i)}: comment is never closed")
                break
            j += 2
            raw, ln = text[i:j], line_of(text, i)
            i = j
            if not raw.startswith("/**") or raw.startswith("/**/") or len(raw) < 6:
                continue
            d = parse_doc(raw, ln, rel, problems)
            sp = d["special"]
            if d["trailing"]:
                if res["items"] and res["items"][-1]["doc"] is None:
                    res["items"][-1]["doc"] = d
                continue
            if sp == "file":
                res["summary"], res["intro"] = split_summary(d["text"])
            elif sp == "defgroup":
                if cur_group is not None:
                    problems.append(f"{rel}:{ln}: @defgroup {d['gid']} inside group {cur_group['id']}: groups are not "
                                    "nested; close the first with /** @} */")
                gid = d["gid"] or f"group-{len(res['groups']) + 1}"
                if not GROUP_ID.match(gid):
                    problems.append(f"{rel}:{ln}: group id '{gid}' must be lowercase letters, digits and hyphens")
                cur_group = {"id": gid, "title": d["title"] or gid, "text": d["text"], "line": ln, "items": [],
                             "header": rel, "codes": d["codes"]}
                res["groups"].append(cur_group)
            elif sp == "end":
                if cur_group is None:
                    problems.append(f"{rel}:{ln}: @{{}} without a group".replace("{}", "}"))
                cur_group = None
            else:
                if pending is not None:
                    problems.append(f"{rel}:{pending['line']}: doc comment is not followed by a declaration")
                pending = d
            continue
        if text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
            continue
        if c == "#":
            j = i
            while j < n and not (text[j] == "\n" and text[j - 1] != "\\"):
                j += 1
            directive = text[i:j]
            ln = line_of(text, i)
            i = j
            m = re.match(r"#\s*(\w+)\s*(.*)", directive, re.S)
            word = m.group(1) if m else ""
            if word == "ifndef":
                last_ifndef = m.group(2).split()[0] if m.group(2).split() else None
                continue
            if word != "define":
                last_ifndef = None
                continue
            dm = re.match(r"(\w+)", m.group(2))
            name = dm.group(1) if dm else ""
            if name and name == last_ifndef:
                last_ifndef = None
                continue
            last_ifndef = None
            trailing = re.search(r"/\*\*<.*?\*/", directive, re.S)
            doc = pending
            if trailing and doc is None:
                doc = parse_doc(trailing.group(0), ln, rel, problems)
            pending = None
            decl = re.sub(r"\s*/\*.*?\*/", "", directive, flags=re.S).strip()
            fm = re.match(r"#\s*define\s+\w+\(([^)]*)\)", decl)
            item = {"kind": "macro", "name": name, "decl": decl, "doc": doc, "line": ln, "members": [],
                    "params": [x.strip() for x in fm.group(1).split(",") if x.strip()] if fm else None, "ret": None, "group": cur_group["id"] if cur_group else None, "header": rel}
            res["items"].append(item)
            if cur_group:
                cur_group["items"].append(item)
            continue
        em = re.match(r'extern\s+"C"\s*\{', text[i:])
        if em:
            i += em.end()
            continue
        if c == "}":
            i += 1
            continue
        j = find_decl_end(text, i)
        raw, ln = text[i:j], line_of(text, i)
        i = j
        while i < n and text[i] in " \t":
            i += 1
        item = classify_decl(raw, ln, rel, pending, problems)
        if item is None:
            pending = None
            continue
        if item["doc"] is None and text.startswith("/**<", i):
            k = text.find("*/", i)
            item["doc"] = parse_doc(text[i:k + 2], line_of(text, i), rel, problems)
            i = k + 2
        pending = None
        item["group"] = cur_group["id"] if cur_group else None
        item["header"] = rel
        res["items"].append(item)
        if cur_group:
            cur_group["items"].append(item)
    if cur_group is not None:
        problems.append(f"{rel}:{cur_group['line']}: group {cur_group['id']} is never closed with /** @}} */")
    for it in res["items"]:
        if it["group"] is None:
            problems.append(f"{rel}:{it['line']}: {it['kind']} {it['name']} is outside any @defgroup")
    return res


def classify_decl(raw, ln, rel, doc, problems):
    """Make an item from the text of one declaration, or None if it is not one we document."""
    flat = " ".join(strip_comments(raw).split())
    item = {"kind": None, "name": None, "decl": strip_docs(raw), "doc": doc, "line": ln, "members": [], "params": None,
            "ret": None}
    sm = re.match(r"(?:typedef\s+)?(struct|union|enum)\s*(\w*)\s*\{", flat)
    if sm:
        kind = "enum" if sm.group(1) == "enum" else "struct"
        b0 = raw.find("{")
        b1 = match_brace(raw, b0)
        name = sm.group(2)
        if flat.startswith("typedef"):
            tm = re.search(r"\}\s*(\w+)\s*;", strip_comments(raw[b1:]))
            name = tm.group(1) if tm else name
        if not name:
            return None
        item.update(kind=kind, name=name)
        item["members"] = parse_members(kind, raw[b0 + 1:b1], rel, ln + raw.count("\n", 0, b0), problems)
        return item
    if re.match(r"(struct|union|enum)\s+\w+\s*;", flat):
        return None
    if flat.startswith("typedef"):
        fm = re.search(r"\(\s*\*\s*(\w+)\s*\)", flat) or re.search(r"(\w+)\s*(?:\[[^\]]*\])?\s*;?$", flat)
        item.update(kind="type", name=fm.group(1) if fm else "?")
        return item
    head = flat.split("{")[0]
    if "(" in head.split("=")[0]:
        info = func_info(head.rstrip("; "))
        if info is None:
            return None
        name, ret, params, plist = info
        item.update(kind="function", name=name, params=params, ret=ret, plist=plist)
        if "{" in raw:                     # a function with a body: show the prototype only
            item["decl"] = strip_docs(raw[:raw.find("{")]).rstrip() + ";"
        return item
    if flat.startswith("extern"):
        vm = re.search(r"(\w+)\s*(?:\[[^\]]*\])?\s*(?:=.*)?;", flat)
        item.update(kind="variable", name=vm.group(1) if vm else "?")
        return item
    return None


# ---------------------------------------------------------------------------------------------------------------------
# Markdown (the few features GUIDE.md and the doc comments use) -> HTML

class Ctx:
    """What the converters need to know: the names that can be linked and where problems go."""

    def __init__(self, root, problems):
        self.root = root
        self.problems = problems
        self.names = {}         # API name -> (target id, owner id)
        self.tags = {}          # struct and enum names (after the keyword struct or enum the tag wins over a function)
        self.apps = {}          # alias of an example -> page id
        self.slugs = {}         # GitHub slug of a guide heading -> id
        self.prefixes = set()   # function name prefixes, to spot calls of functions that do not exist
        self.known_funcs = set()
        self.path = ""
        self.self_id = None

    def problem(self, line, msg):
        self.problems.append(f"{self.path}:{line}: {msg}")


def link_idents(text, ctx, tag=False):
    """Link the known API names in already escaped plain text. tag: the text follows the keyword struct or enum."""
    def rep(m):
        w = m.group(0)
        t = ctx.names.get(w)
        if w in ctx.tags and (t is None or tag or re.search(r"\b(enum|struct|union)\s+$", text[max(0, m.start() - 8):m.start()])):
            t = ctx.tags[w]
        if t is None or ctx.self_id in t:
            return w
        return f'<a class="xr" href="#{t[0]}">{w}</a>'
    return IDENT.sub(rep, text)


def check_calls(text, ctx, line):
    for m in re.finditer(r"\b(\w+)\(", text):
        w = m.group(1)
        if "_" in w and w.split("_")[0] in ctx.prefixes and w not in ctx.known_funcs and w not in ctx.names:
            ctx.problem(line, f"{w}() is not a function in the API headers")


def highlight_c(code, ctx):
    """C source -> HTML with syntax classes and links to known names."""
    out, pos, after_tag = [], 0, False
    for m in C_TOKEN.finditer(code):
        out.append(esc(code[pos:m.start()]))
        pos = m.end()
        kind, tok = m.lastgroup, m.group(0)
        if kind == "com":
            out.append(f'<span class="c-com">{link_idents(esc(tok), ctx)}</span>')
        elif kind == "str":
            out.append(f'<span class="c-str">{esc(tok)}</span>')
        elif kind == "pp":
            out.append(f'<span class="c-pp">{esc(tok)}</span>')
        elif kind == "num":
            out.append(f'<span class="c-num">{esc(tok)}</span>')
        elif tok in C_KEYWORDS:
            out.append(f'<span class="c-kw">{tok}</span>')
            after_tag = tok in ("struct", "enum", "union")
            continue
        elif tok in C_TYPES:
            out.append(f'<span class="c-ty">{tok}</span>')
        else:
            out.append(link_idents(tok, ctx, after_tag))
        after_tag = False
    out.append(esc(code[pos:]))
    return "".join(out)


def highlight_cmake(code):
    out = []
    for ln in code.split("\n"):
        m = re.match(r"^(.*?)(#.*)$", ln)
        if m and m.group(1).count('"') % 2 == 0:
            out.append(esc(m.group(1)) + f'<span class="c-com">{esc(m.group(2))}</span>')
        else:
            out.append(esc(ln))
    return "\n".join(out)


def code_block(code, lang, ctx, caption=None):
    if lang in ("c", "h", "cpp"):
        body = highlight_c(code, ctx)
    elif lang == "cmake":
        body = highlight_cmake(code)
    else:
        body = esc(code)
    label = caption or lang
    copy = "" if lang in ("", "text", "ascii") else '<button type="button" class="copy">Copy</button>'
    bar = f'<div class="cb-bar"><span class="cb-lang">{esc(label)}</span>{copy}</div>' if (label or copy) else ""
    return f'<div class="codeblock">{bar}<pre tabindex="0"><code>{body}</code></pre></div>'


def app_alias_page(code, ctx):
    c = code.strip().rstrip("/")
    if c.startswith("apps/"):
        c = c[5:]
    return ctx.apps.get(c)


def inline(text, ctx, line=0, link=True):
    """Inline Markdown: `code`, **bold**, [text](url), backslash escapes."""
    out, buf, i, n = [], [], 0, len(text)

    def flush():
        if buf:
            s = esc("".join(buf))
            out.append(link_idents(s, ctx) if link else s)
            buf.clear()

    while i < n:
        c = text[i]
        if c == "\\" and i + 1 < n and text[i + 1] in "\\`*_[]()|#<>{}!":
            buf.append(text[i + 1])
            i += 2
        elif c == "`":
            run = len(text[i:]) - len(text[i:].lstrip("`"))
            j = text.find("`" * run, i + run)
            while j >= 0 and text[j + run:j + run + 1] == "`":
                j = text.find("`" * run, j + run + 1)
            if j < 0:
                buf.append(text[i:i + run])
                i += run
                continue
            flush()
            code = text[i + run:j].replace("\\|", "|")
            if code[:1] == " " and code[-1:] == " " and code.strip():
                code = code[1:-1]
            check_calls(code, ctx, line)
            page = app_alias_page(code, ctx) if link else None
            if page:
                out.append(f'<a class="xr" href="#{page}"><code>{esc(code)}</code></a>')
            else:
                if re.fullmatch(r"examples/\w+", code.strip()):
                    ctx.problem(line, f"there is no example app '{code.strip()}'")
                out.append(f"<code>{link_idents(esc(code), ctx) if link else esc(code)}</code>")
            i = j + run
        elif text.startswith("**", i) and text.find("**", i + 2) > i + 2:
            j = text.find("**", i + 2)
            flush()
            out.append(f"<strong>{inline(text[i + 2:j], ctx, line, link)}</strong>")
            i = j + 2
        elif c == "[":
            m = re.match(r"\[((?:[^\]\\]|\\.)*)\]\(([^)\s]+)\)", text[i:])
            if not m:
                buf.append(c)
                i += 1
                continue
            flush()
            out.append(render_link(m.group(1), m.group(2), ctx, line))
            i += m.end()
        else:
            buf.append(c)
            i += 1
    flush()
    return "".join(out)


def render_link(label, url, ctx, line):
    inner = inline(label, ctx, line, link=False)
    if url.startswith("#"):
        target = ctx.slugs.get(url[1:])
        if target is None:
            ctx.problem(line, f"broken link {url}: no such section in GUIDE.md")
            return f'<span class="broken">{inner}</span>'
        return f'<a href="#{target}">{inner}</a>'
    if re.match(r"https?://", url):
        return f'<a class="ext" href="{attr(url)}" target="_blank" rel="noopener noreferrer">{inner}</a>'
    path = url.split("#")[0]
    if path and not (ctx.root / path).exists():
        ctx.problem(line, f"broken link {url}: no such file")
    page = app_alias_page(path, ctx) if path else None
    if page:
        return f'<a href="#{page}">{inner}</a>'
    return f'<span class="path" title="{attr(url)}">{inner}</span>'


def split_row(line):
    """Cells of a Markdown table row. \\| is a |; a | inside a code span does not split."""
    s = line.strip()
    if s.startswith("|"):
        s = s[1:]
    cells, cur, i, in_code = [], "", 0, 0
    while i < len(s):
        c = s[i]
        if c == "\\" and i + 1 < len(s) and s[i + 1] == "|":
            cur += "\\|"
            i += 2
            continue
        if c == "`":
            j = i
            while j < len(s) and s[j] == "`":
                j += 1
            run = j - i
            in_code = 0 if in_code == run else (run if not in_code else in_code)
            cur += s[i:j]
            i = j
            continue
        if c == "|" and not in_code:
            cells.append(cur.strip())
            cur = ""
        else:
            cur += c
        i += 1
    if cur.strip() or not s.endswith("|"):
        cells.append(cur.strip())
    return cells


TABLE_SEP = re.compile(r"^\s*\|?\s*:?-{2,}:?\s*(\|\s*:?-{2,}:?\s*)*\|?\s*$")
LIST_ITEM = re.compile(r"^(\s*)([-*]|\d+\.)\s+(.*)$")


def parse_blocks(lines, line0, ctx):
    """Split Markdown lines into blocks: p, ul, ol, table, code. line0 is the file line of lines[0]."""
    blocks, i, n = [], 0, len(lines)
    while i < n:
        ln = lines[i]
        if not ln.strip():
            i += 1
            continue
        fm = re.match(r"^\s*```\s*(\w*)\s*$", ln)
        if fm:
            j = i + 1
            while j < n and not re.match(r"^\s*```\s*$", lines[j]):
                j += 1
            blocks.append(("code", fm.group(1), "\n".join(lines[i + 1:j]), line0 + i + 1))
            i = j + 1
            continue
        if "|" in ln and i + 1 < n and TABLE_SEP.match(lines[i + 1]) and "-" in lines[i + 1]:
            head = split_row(ln)
            j, rows = i + 2, []
            while j < n and lines[j].strip() and "|" in lines[j]:
                rows.append((line0 + j, split_row(lines[j])))
                j += 1
            blocks.append(("table", head, rows, line0 + i))
            i = j
            continue
        lm = LIST_ITEM.match(ln)
        if lm:
            items, j = [], i
            while j < n:
                m2 = LIST_ITEM.match(lines[j])
                if m2 and not m2.group(1):
                    items.append([m2.group(3).strip(), line0 + j])
                elif m2:
                    ctx.problem(line0 + j, "nested lists are not supported; use one level")
                    items[-1][0] += " " + m2.group(3).strip()
                elif lines[j].strip() and lines[j].startswith(" ") and items:
                    items[-1][0] += " " + lines[j].strip()
                elif not lines[j].strip() and j + 1 < n and LIST_ITEM.match(lines[j + 1]) \
                        and not LIST_ITEM.match(lines[j + 1]).group(1):
                    pass
                else:
                    break
                j += 1
            blocks.append(("ol" if lm.group(2)[0].isdigit() else "ul", items, None, line0 + i))
            i = j
            continue
        if ln.startswith(">") or ln.startswith("![") or re.match(r"\s*</?\w+[^>]*>\s*$", ln) or re.match(r"^#{4,} ", ln):
            ctx.problem(line0 + i, "unsupported Markdown here (block quote, HTML, image or #### heading)")
        j, para = i, []
        while j < n and lines[j].strip() and not re.match(r"^\s*```", lines[j]) \
                and not (j > i and LIST_ITEM.match(lines[j])) \
                and not (j > i and "|" in lines[j] and j + 1 < n and TABLE_SEP.match(lines[j + 1])):
            para.append(lines[j].strip())
            j += 1
        blocks.append(("p", " ".join(para), None, line0 + i))
        i = j
    return blocks


def render_blocks(blocks, ctx):
    out = []
    for kind, a, b, line in blocks:
        if kind == "p":
            out.append(f"<p>{inline(a, ctx, line)}</p>")
        elif kind in ("ul", "ol"):
            lis = "".join(f"<li>{inline(t, ctx, ln)}</li>" for t, ln in a)
            out.append(f"<{kind}>{lis}</{kind}>")
        elif kind == "table":
            ths = "".join(f'<th scope="col">{inline(c, ctx, line)}</th>' for c in a)
            trs = []
            for ln, cells in b:
                cells = (cells + [""] * len(a))[:len(a)]
                trs.append("<tr>" + "".join(f"<td>{inline(c, ctx, ln)}</td>" for c in cells) + "</tr>")
            out.append(f'<div class="tablewrap"><table><thead><tr>{ths}</tr></thead><tbody>{"".join(trs)}</tbody>'
                       "</table></div>")
        elif kind == "code":
            if a in ("c", "h"):
                check_calls(strip_comments(b), ctx, line)
            out.append(code_block(b, a, ctx))
    return "\n".join(out)


def md_html(lines, line0, ctx):
    return render_blocks(parse_blocks(lines, line0, ctx), ctx)


# ---------------------------------------------------------------------------------------------------------------------
# GUIDE.md

def parse_guide(path, ctx):
    """{'title', 'intro': lines, 'sections': [{'title','raw','id','line','lines','subs':[{...}]}]}"""
    lines = path.read_text().split("\n")
    guide = {"title": "", "intro": [], "intro_line": 1, "sections": []}
    in_fence, cur, seen = False, None, {}

    def new_id(title):
        slug = gh_slug(title)
        k = seen.get(slug, 0)
        seen[slug] = k + 1
        full = slug if k == 0 else f"{slug}-{k}"
        gid = "guide-" + slug_id(full)
        ctx.slugs[full] = gid
        return gid

    for n, ln in enumerate(lines, 1):
        if re.match(r"^\s*```", ln):
            in_fence = not in_fence
        hm = None if in_fence else re.match(r"^(#{1,3}) +(.*?) *#*$", ln)
        if hm:
            level, title = len(hm.group(1)), hm.group(2)
            if level == 1 and not guide["title"]:
                guide["title"], cur = title, "intro"
                guide["intro_line"] = n + 1
                continue
            if level == 2:
                sec = {"title": re.sub(r"`|\*\*", "", title), "raw": title, "id": new_id(title), "line": n,
                       "lines": [], "subs": []}
                guide["sections"].append(sec)
                cur = sec
                continue
            if level == 3 and guide["sections"]:
                sub = {"title": re.sub(r"`|\*\*", "", title), "raw": title, "id": new_id(title), "line": n,
                       "lines": []}
                guide["sections"][-1]["subs"].append(sub)
                cur = sub
                continue
        if cur == "intro":
            guide["intro"].append(ln)
        elif cur is not None:
            cur["lines"].append(ln)
    return guide


# ---------------------------------------------------------------------------------------------------------------------
# example apps

def example_apps(root):
    """(display name, folder) of the apps that get a page: starter, examples/*, telemetry_node. Nothing else."""
    apps = []
    if (root / "apps" / "starter" / "app.c").is_file():
        apps.append(("starter", root / "apps" / "starter"))
    ex = root / "apps" / "examples"
    for d in sorted(ex.glob("*/app.c")) if ex.is_dir() else []:
        apps.append((f"examples/{d.parent.name}", d.parent))
    if (root / "apps" / "telemetry_node" / "app.c").is_file():
        apps.append(("telemetry_node", root / "apps" / "telemetry_node"))
    return apps


def parse_example(name, folder, root, problems):
    rel = str((folder / "app.c").relative_to(root))
    src = (folder / "app.c").read_text()
    ex = {"name": name, "id": "example-" + slug_id(name.split("/")[-1]), "summary": "", "desc": [], "files": [],
          "calls": [], "path": rel}
    m = re.match(r"\s*/\*(.*?)\*/", src, re.S)
    if not m:
        problems.append(f"{rel}:1: the app needs a leading /* */ comment that says what it does")
    else:
        lines = [re.sub(r"^\s*\*? ?", "", ln).rstrip() for ln in m.group(1).split("\n")]
        while lines and not lines[0].strip():
            lines.pop(0)
        if lines:
            lines[0] = re.sub(r"^[\w./]+:\s*", "", lines[0])
            ex["summary"], ex["desc"] = split_summary(lines)
    seen = set()
    for pat in HOOK_FILES:
        for f in sorted(folder.glob(pat)):
            if f.is_file() and f.name not in seen:
                seen.add(f.name)
                ex["files"].append((f.name, f.read_text()))
    code = strip_comments(src)
    ex["tags"] = set(re.findall(r"\b(?:struct|enum|union)\s+(\w+)", code))
    defined = set(re.findall(r"^[A-Za-z_][\w \t\*]*?\b(\w+)\s*\([^;{]*\)\s*\n?\s*\{", code, re.M))
    ex["idents"] = [w for w in dict.fromkeys(re.findall(r"[A-Za-z_]\w*", code)) if w not in defined]
    return ex


# ---------------------------------------------------------------------------------------------------------------------
# compile the @code examples

def has_toplevel_function(code):
    """True if the example defines a function at top level (a type, a name and (...) before a {)."""
    code = strip_comments(code)
    depth, seg, i, n = 0, 0, 0, len(code)
    while i < n:
        c = code[i]
        if c == '"':
            j = i + 1
            while j < n and code[j] != '"':
                j += 2 if code[j] == "\\" else 1
            i = j
        elif c == "{":
            if depth == 0:
                head = " ".join(code[seg:i].split())
                if re.match(r"^(?:(?:static|inline|extern|const|unsigned|signed|struct|enum)\s+)*[A-Za-z_]\w*[\s*]+"
                            r"[A-Za-z_]\w*\s*\(.*\)$", head) \
                        and not re.match(r"^(if|while|for|switch|else|do|return)\b", head):
                    return True
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                seg = i + 1
        elif c == ";" and depth == 0:
            seg = i + 1
        i += 1
    return False


def compile_examples(root, codes, headers):
    """Compile every @code example with the host gcc. Returns (problems, number that compiled)."""
    inc = ["-I", str(root / "harness" / "Inc"), "-I", str(root / "harness" / "sim"), "-I", str(root / "common" / "Inc")]
    pre = "#include <stdbool.h>\n#include <stddef.h>\n#include <stdint.h>\n#include <string.h>\n#include <math.h>\n"
    pre += '#include "node_api.h"\n#include "sim.h"\n'
    for h in headers:
        if h.startswith("drivers/"):
            inc += ["-I", str(root / Path(h).parent)]
            pre += f'#include "{Path(h).name}"\n'
    flags = ["gcc", "-std=gnu11", "-fsyntax-only", "-Wall", "-Werror", "-Wno-unused-variable", "-Wno-unused-function",
             "-Wno-unused-but-set-variable", "-x", "c", "-"] + inc

    def one(item):
        path, line, code = item
        if has_toplevel_function(code):
            src = pre + f'#line {line} "{path}"\n{code}\n'
        else:
            src = pre + f'#line 1 "wrapper"\nvoid doc_example(void)\n{{\n#line {line} "{path}"\n{code}\n}}\n'
        try:
            r = subprocess.run(flags, input=src, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        except FileNotFoundError:
            return [f"{path}:{line}: gcc not found: install it to check the examples"]
        if r.returncode == 0:
            return []
        msgs = [x for x in r.stdout.split("\n") if re.search(r"error:|warning:", x)] or r.stdout.strip().split("\n")[:2]
        m = re.match(r"(.*?):(\d+):(?:\d+:)? (?:error|warning): (.*)", msgs[0])
        if m:
            return [f"{m.group(1)}:{m.group(2)}: @code example does not compile: {m.group(3)}"]
        return [f"{path}:{line}: @code example does not compile: {msgs[0]}"]

    with ThreadPoolExecutor(max_workers=min(16, (os.cpu_count() or 2) * 2)) as pool:
        results = list(pool.map(one, codes))
    return [p for r in results for p in r], sum(1 for r in results if not r)


# ---------------------------------------------------------------------------------------------------------------------
# the model: everything parsed

def section_of(header):
    if header.startswith("drivers/"):
        return "drivers"
    return "simulator" if "/sim/" in header else "api"


def header_files(root):
    heads = [root / "harness" / "Inc" / "node_api.h", root / "harness" / "sim" / "sim.h"]
    drivers = root / "drivers"
    for d in sorted(drivers.iterdir()) if drivers.is_dir() else []:
        if (d / f"{d.name}.h").is_file():
            heads.append(d / f"{d.name}.h")
    return [h for h in heads if h.is_file()]


def load(root):
    problems = []
    headers = [parse_header(h, root, problems) for h in header_files(root)]
    ctx = Ctx(root, problems)
    gids = {}
    for h in headers:
        for g in h["groups"]:
            if g["id"] in gids:
                problems.append(f"{h['path']}:{g['line']}: group id '{g['id']}' is already used in {gids[g['id']]}")
            gids[g["id"]] = h["path"]
            g["page"] = "api-" + slug_id(g["id"])
            g["section"] = section_of(h["path"])
    items = [it for h in headers for it in h["items"]]
    ids = {}
    istag = lambda it: it["kind"] in ("struct", "enum")
    for it in sorted(items, key=istag):         # a struct or enum named like a function gets the longer id
        it["id"] = slug_id(it["name"])
        if it["id"] in ids and istag(it):
            it["id"] = f"{it['kind']}-{it['id']}"
        if it["id"] in ids:
            problems.append(f"{it['header']}:{it['line']}: {it['name']} has the same page id as {ids[it['id']]}")
        ids[it["id"]] = it["name"]
        if istag(it):
            ctx.tags[it["name"]] = (it["id"], it["id"])
            ctx.names.setdefault(it["name"], (it["id"], it["id"]))
        else:
            ctx.names[it["name"]] = (it["id"], it["id"])
        if it["kind"] == "function" or (it["kind"] == "macro" and it["params"] is not None):
            ctx.known_funcs.add(it["name"])
            ctx.prefixes.add(it["name"].split("_")[0])
    for it in items:
        for m in it["members"]:
            m["id"] = None
            if it["kind"] == "enum":
                mid = slug_id(m["name"])
                if mid not in ids:
                    ids[mid] = m["name"]
                    m["id"] = mid
                    ctx.names.setdefault(m["name"], (mid, it["id"]))
    apps = [parse_example(n, f, root, problems) for n, f in example_apps(root)]
    for a in apps:
        for alias in {a["name"], a["name"].split("/")[-1], "apps/" + a["name"]}:
            ctx.apps[alias] = a["id"]
    guide = parse_guide(root / "GUIDE.md", ctx)
    used = {}
    for a in apps:
        a["calls"] = [w for w in a["idents"] if w in ctx.known_funcs]
        for it in items:
            if (it["name"] in a["tags"]) if it["kind"] in ("struct", "enum") else (it["name"] in a["idents"]):
                used.setdefault(it["id"], []).append(a)
    names = [it["name"] for it in items]
    model = {"root": root, "headers": headers, "items": items, "ctx": ctx, "apps": apps, "guide": guide, "used": used,
             "dups": {n for n in names if names.count(n) > 1}}
    ctx.model = model
    return model


def check_docs(model):
    """The doc rules of the contract. Returns problem strings (compiling the examples is separate)."""
    problems = []
    names = {it["name"] for it in model["items"]}
    for it in model["items"]:
        where = f"{it['header']}:{it['line']}"
        doc = it["doc"]
        if doc is None:
            problems.append(f"{where}: {it['kind']} {it['name']} has no doc comment")
            continue
        if not split_summary(doc["text"])[0]:
            problems.append(f"{where}: {it['name']} has no summary sentence")
        if it["kind"] == "function":
            declared = it["params"]
            documented = [p["name"] for p in doc["params"]]
            for p in declared:
                if p is None:
                    problems.append(f"{where}: {it['name']} has a parameter without a name")
                elif documented.count(p) == 0:
                    problems.append(f"{where}: {it['name']}: parameter {p} has no @param")
                elif documented.count(p) > 1:
                    problems.append(f"{where}: {it['name']}: parameter {p} has more than one @param")
            for p in doc["params"]:
                if p["name"] not in declared:
                    problems.append(f"{it['header']}:{p['line']}: {it['name']}: @param {p['name']} is not a parameter")
                elif not p["text"].strip():
                    problems.append(f"{it['header']}:{p['line']}: {it['name']}: @param {p['name']} has no text")
            void = it["ret"].strip() == "void"
            if void and doc["ret"] is not None:
                problems.append(f"{it['header']}:{doc['ret']['line']}: {it['name']} returns void but has @return")
            if not void and doc["ret"] is None:
                problems.append(f"{where}: {it['name']} returns a value but has no @return")
        elif it["kind"] == "macro" and it["params"] is not None:
            documented = [p["name"] for p in doc["params"]]
            for p in it["params"]:
                if documented.count(p) != 1:
                    problems.append(f"{where}: {it['name']}: parameter {p} needs exactly one @param")
            for p in doc["params"]:
                if p["name"] not in it["params"]:
                    problems.append(f"{it['header']}:{p['line']}: {it['name']}: @param {p['name']} is not a parameter")
        elif doc["params"] or doc["ret"]:
            problems.append(f"{where}: {it['name']} is not a function but has @param or @return")
        for sv in doc["see"]:
            for nm in sv["names"]:
                if nm not in names:
                    problems.append(f"{it['header']}:{sv['line']}: @see {nm}: no such name in the API headers")
        for m in it["members"]:
            if not m["doc"]:
                problems.append(f"{it['header']}:{m['line']}: {it['name']}.{m['name']} has no description "
                                "(/**< text */)")
    for h in model["headers"]:
        if not h["summary"]:
            problems.append(f"{h['path']}:1: no /** @file */ comment with a one-line summary")
    return problems


def all_codes(model):
    """(path, line, code) of every @code example, in headers and groups."""
    codes = []
    for h in model["headers"]:
        for g in h["groups"]:
            codes += [(h["path"], c["line"], c["code"]) for c in g["codes"]]
        for it in h["items"]:
            if it["doc"]:
                codes += [(h["path"], c["line"], c["code"]) for c in it["doc"]["codes"]]
    return codes


# ---------------------------------------------------------------------------------------------------------------------
# HTML pages

def summary_of(it):
    return split_summary(it["doc"]["text"])[0] if it["doc"] else ""


def first_sentence(text):
    t = " ".join(text.split())
    m = re.match(r"^(.*?[.!?])(\s|$)", t)
    return m.group(1) if m else t


def first_para(lines):
    """The first plain paragraph of some Markdown lines (no table, list or code)."""
    para = []
    in_code = False
    for ln in lines:
        if ln.strip().startswith("```"):
            in_code = not in_code
            continue
        if in_code or ln.strip().startswith(("|", "- ", "1. ")):
            if para:
                break
            continue
        if ln.strip():
            para.append(ln.strip())
        elif para:
            break
    return " ".join(para)


def shown_name(it, model):
    """The name as listed; a struct or enum that shares its name with a function gets its keyword."""
    return f"{it['kind']} {it['name']}" if it["kind"] in ("struct", "enum") and it["name"] in model["dups"] else it["name"]


def is_func(it):
    return it["kind"] == "function" or (it["kind"] == "macro" and it["params"] is not None)


def is_const(it):
    return (it["kind"] == "macro" and it["params"] is None) or it["kind"] == "variable"


def is_type(it):
    return it["kind"] in ("struct", "enum", "type")


def func_text(it, multiline):
    """The prototype as text; with more than one parameter and multiline, one parameter per line."""
    ret = it["ret"]
    sep = "" if ret.endswith("*") or not ret else " "
    pl = it["plist"]
    if multiline and len(pl) > 1:
        return f"{ret}{sep}{it['name']}(\n    " + ",\n    ".join(pl) + ");"
    return f"{ret}{sep}{it['name']}({', '.join(pl)});"


def func_cell(it, ctx):
    """name(parameters) for a summary table or the index: the name linked, parameter types linked when ours."""
    ctx.self_id = None
    if it["kind"] == "function":
        params = ", ".join(highlight_c(p, ctx) for p in it["plist"])
    else:
        params = ", ".join(esc(p) for p in it["params"])
    return f'<code><a href="#{it["id"]}">{esc(it["name"])}</a>({params})</code>'


def jd_table(caption, heads, rows, cls=""):
    ths = "".join(f'<th scope="col">{h}</th>' for h in heads)
    return (f'<div class="tablewrap jd {cls}"><table><caption><span>{esc(caption)}</span></caption>'
            f'<thead><tr>{ths}</tr></thead><tbody>{"".join(rows)}</tbody></table></div>')


def const_value(it):
    if it["kind"] == "variable":
        return "variable"
    m = re.match(r"#\s*define\s+\w+\s*(.*)", it["decl"], re.S)
    v = " ".join((m.group(1) if m else "").replace("\\\n", " ").split())
    return v if len(v) <= 36 else v[:35] + "…"


def entry_list(items, ctx):
    return item_list(items, ctx)


def prevnext(prev, nxt):
    if not (prev or nxt):
        return ""
    a = f'<a class="prev" rel="prev" href="#{prev[0]}"><span>Prev</span> {esc(prev[1])}</a>' if prev else "<span></span>"
    b = f'<a class="next" rel="next" href="#{nxt[0]}"><span>Next</span> {esc(nxt[1])}</a>' if nxt else "<span></span>"
    return f'<nav class="prevnext" aria-label="Previous and next page">{a}{b}</nav>'


def render_item(it, model):
    ctx = model["ctx"]
    ctx.self_id = it["id"]
    ctx.path = it["header"]
    doc = it["doc"] or {"text": [], "params": [], "ret": None, "notes": [], "codes": [], "see": [], "line": it["line"]}
    summary, rest = split_summary(doc["text"])
    line = doc["line"]
    sig = func_text(it, True) if it["kind"] == "function" else it["decl"]
    o = [f'<section class="entry" id="{it["id"]}">',
         f'<h3><code class="nm">{esc(it["name"])}</code>'
         f'<a class="self" href="#{it["id"]}" aria-label="Link to {attr(it["name"])}">#</a></h3>',
         f'<pre class="sig" tabindex="0"><code>{highlight_c(sig, ctx)}</code></pre>']
    if summary:
        o.append(f'<p class="sum">{inline(summary, ctx, line)}</p>')
    if rest:
        o.append(f'<div class="details-text">{md_html(rest, line, ctx)}</div>')
    if it["members"]:
        is_enum = it["kind"] == "enum"
        rows = []
        for m in it["members"]:
            rid = f' id="{m["id"]}"' if m["id"] else ""
            second = esc(m["type"]) if is_enum else highlight_c(m["type"], ctx)
            rows.append(f'<tr{rid}><th scope="row"><code>{esc(m["name"])}</code></th><td><code>{second}</code></td>'
                        f'<td>{inline(m["doc"] or "", ctx, m["line"])}</td></tr>')
        heads = ("Enum Constants", "Enum Constant", "Value") if is_enum else ("Fields", "Field", "Type")
        o.append(jd_table(heads[0], [heads[1], heads[2], "Description"], rows, "members"))
    dl = []
    if doc["params"]:
        dd = "".join(f'<dd><code>{esc(p["name"])}</code>{" <span class=dir>[" + esc(p["dir"]) + "]</span>" if p["dir"] else ""}'
                     f' - {inline(p["text"], ctx, p["line"])}</dd>' for p in doc["params"])
        dl.append(f"<dt>Parameters:</dt>{dd}")
    if doc["ret"]:
        dl.append(f'<dt>Returns:</dt><dd>{inline(doc["ret"]["text"], ctx, doc["ret"]["line"])}</dd>')
    if doc["notes"]:
        dl.append("<dt>Note:</dt>" + "".join(f'<dd>{inline(n["text"], ctx, n["line"])}</dd>' for n in doc["notes"]))
    ex = [c for c in doc["codes"] if not c["inline"]]
    if ex:
        dl.append("<dt>Example:</dt>" + "".join(f"<dd>{code_block(c['code'], 'c', ctx, 'example')}</dd>" for c in ex))
    used = model["used"].get(it["id"], [])
    if used:
        dl.append("<dt>Used in:</dt><dd>" + ", ".join(f'<a href="#{a["id"]}">{esc(a["name"])}</a>' for a in used) + "</dd>")
    see = [nm for sv in doc["see"] for nm in sv["names"] if nm in ctx.names]
    if see:
        dl.append("<dt>See Also:</dt><dd>" + ", ".join(
            f'<a class="xr" href="#{ctx.names[nm][0]}"><code>{esc(nm)}</code></a>' for nm in see) + "</dd>")
    if dl:
        o.append(f'<dl class="notes">{"".join(dl)}</dl>')
    o.append("</section>")
    ctx.self_id = None
    return "\n".join(o)


def item_list(items, ctx):
    lis = []
    for it in items:
        s = summary_of(it)
        lis.append(f'<li><a href="#{it["id"]}"><code>{esc(shown_name(it, ctx.model))}</code></a>'
                   f'{"<span>" + inline(s, ctx, 0, link=False) + "</span>" if s else ""}</li>')
    return f'<ul class="glance-list">{"".join(lis)}</ul>'


def group_order(model):
    return [g for h in model["headers"] for g in h["groups"]]


def render_group_page(g, model):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = g["header"], None
    items = g["items"]
    parts = [("Type", [i for i in items if is_type(i)]), ("Constant", [i for i in items if is_const(i)]),
             ("Function", [i for i in items if is_func(i)])]
    pg = g["page"]
    sub = ['<span class="sn-lab">Summary:</span>']
    for lab, its in parts:
        sub.append(f'<a href="#{pg}-{lab.lower()}-summary">{lab}</a>' if its else f"<span>{lab}</span>")
        sub.append('<span class="sn-sep" aria-hidden="true">|</span>')
    sub.pop()
    sub.append('<span class="sn-gap"></span><span class="sn-lab">Detail:</span>')
    for lab, its in parts:
        sub.append(f'<a href="#{pg}-{lab.lower()}-details">{lab}</a>' if its else f"<span>{lab}</span>")
        sub.append('<span class="sn-sep" aria-hidden="true">|</span>')
    sub.pop()
    hname = Path(g["header"]).name
    order = group_order(model)
    k = order.index(g)
    o = [f'<article class="page" id="{pg}">', f'<div class="subnav-src" hidden>{"".join(sub)}</div>',
         f'<p class="crumb"><a href="#{g["section"]}">{SECTIONS[g["section"]]}</a> &rsaquo; '
         f'<code>#include "{esc(hname)}"</code></p>',
         f'<h1><span class="kicker">Group</span> {esc(g["title"])}</h1>']
    if g["text"]:
        o.append(f'<div class="prose intro">{md_html(g["text"], g["line"], ctx)}</div>')
    for lab, its in parts:
        if not its:
            continue
        rows = []
        for it in its:
            s = summary_of(it)
            desc = inline(s, ctx, 0) if s else ""
            if lab == "Type":
                first = esc(it["kind"] if it["kind"] != "type" else "typedef")
                name = f'<code><a href="#{it["id"]}">{esc(it["name"])}</a></code>'
            elif lab == "Constant":
                first = f"<code>{esc(const_value(it))}</code>"
                name = f'<code><a href="#{it["id"]}">{esc(it["name"])}</a></code>'
            else:
                first = f"<code>{highlight_c(it['ret'], ctx)}</code>" if it["kind"] == "function" else "<code>macro</code>"
                name = func_cell(it, ctx)
            rows.append(f'<tr><td class="first">{first}</td><th scope="row">{name}</th><td>{desc}</td></tr>')
        heads = {"Type": ("Kind", "Type"), "Constant": ("Value", "Constant"), "Function": ("Return type", "Function")}[lab]
        o.append(f'<section class="summary" id="{pg}-{lab.lower()}-summary"><h2 class="sr">{lab} Summary</h2>'
                 + jd_table(f"{lab} Summary", [heads[0], heads[1], "Description"], rows) + "</section>")
    for lab, its in parts:
        if its:
            o.append(f'<section class="details" id="{pg}-{lab.lower()}-details"><h2 class="band-h">{lab} Details</h2>'
                     + "\n".join(render_item(i, model) for i in its) + "</section>")
    o.append(prevnext((order[k - 1]["page"], order[k - 1]["title"]) if k else None,
                      (order[k + 1]["page"], order[k + 1]["title"]) if k + 1 < len(order) else None))
    o.append("</article>")
    return "\n".join(o)


def package_tables(heads, model, h2=True):
    ctx = model["ctx"]
    o = []
    for h in heads:
        ctx.path, ctx.self_id = h["path"], None
        name = Path(h["path"]).name
        o.append(f'<section class="pkg"><h2 class="band-h">Package <code>{esc(name)}</code></h2>')
        if h["summary"]:
            o.append(f'<p class="sum">{inline(h["summary"], ctx, 1)}</p>')
        rows = []
        for g in h["groups"]:
            d = first_sentence(split_summary(g["text"])[0]) if g["text"] else ""
            rows.append(f'<tr><th scope="row"><a href="#{g["page"]}">{esc(g["title"])}</a></th>'
                        f'<td>{inline(d, ctx, g["line"]) if d else ""}</td></tr>')
        o.append(jd_table(f"Groups in {name}", ["Group", "Description"], rows))
        o.append("</section>")
    return "\n".join(o)


def render_section_page(sec, model):
    ctx = model["ctx"]
    if sec == "api":
        heads, title = model["headers"], "API"
        lead = ('Every function, type and constant you can use in an app. A header is a package here and a group is '
                'one topic inside it. Start with <a href="#api-app">the functions you write</a> or search.')
        lead = f'<p class="lead">{lead}</p>' if "api-app" in {g["page"] for g in group_order(model)} else \
            '<p class="lead">Every function, type and constant you can use in an app, by header and group.</p>'
    else:
        heads, title = [h for h in model["headers"] if section_of(h["path"]) == sec], SECTIONS[sec]
        lead = ""
    o = [f'<article class="page" id="{sec}">', f"<h1>{title}</h1>", lead]
    o.append(package_tables(heads, model) if heads else "<p>Nothing documented here yet.</p>")
    o.append("</article>")
    return "\n".join(o)


def render_example(a, model, prev=None, nxt=None):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = a["path"], None
    o = [f'<article class="page" id="{a["id"]}">', '<p class="crumb"><a href="#examples">Examples</a></p>',
         f'<h1><span class="kicker">Example</span> <code>{esc(a["name"])}</code></h1>']
    if a["summary"]:
        o.append(f'<p class="sum">{inline(a["summary"], ctx, 1)}</p>')
    if a["desc"]:
        o.append(f'<div class="prose">{md_html(a["desc"], 1, ctx)}</div>')
    o.append('<h2 class="band-h">Run it</h2>' + code_block(f"./node sim {a['name']}", "sh", ctx, "shell"))
    if a["calls"]:
        by_name = {x["name"]: x for x in model["items"] if x["kind"] in ("function", "macro")}
        rows = []
        for w in a["calls"]:
            it = by_name[w]
            rows.append(f'<tr><th scope="row">{func_cell(it, ctx)}</th><td>{inline(summary_of(it), ctx, 0)}</td></tr>')
        o.append('<h2 class="band-h">API calls it uses</h2>' + jd_table("Functions used", ["Function", "Description"], rows))
    o.append('<h2 class="band-h">Source</h2>')
    for fname, src in a["files"]:
        lang = "c" if fname.endswith((".c", ".h")) else ("cmake" if fname.endswith(".cmake") else "text")
        o.append(code_block(src.rstrip("\n"), lang, ctx, fname))
    o.append(prevnext(prev, nxt))
    o.append("</article>")
    return "\n".join(o)


def render_examples_page(model):
    ctx = model["ctx"]
    rows = [f'<tr><th scope="row"><a href="#{a["id"]}"><code>{esc(a["name"])}</code></a></th>'
            f'<td>{inline(a["summary"], ctx, 0)}</td></tr>' for a in model["apps"]]
    return ('<article class="page" id="examples"><h1>Examples</h1><p class="lead">Complete apps you can copy. Each one '
            'runs in the simulator with <code>./node sim &lt;app&gt;</code>.</p>'
            + jd_table("Examples", ["Example", "Description"], rows) + "</article>")


def render_guide_page(sec, model, prev=None, nxt=None):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = "GUIDE.md", None
    o = [f'<article class="page" id="{sec["id"]}">', '<p class="crumb"><a href="#guide">Guide</a></p>',
         f'<h1>{inline(sec["raw"], ctx, sec["line"], link=False)}</h1>']
    if any(x.strip() for x in sec["lines"]):
        o.append(f'<div class="prose">{md_html(sec["lines"], sec["line"] + 1, ctx)}</div>')
    for sub in sec["subs"]:
        o.append(f'<section class="sub" id="{sub["id"]}"><h2 class="band-h">{inline(sub["raw"], ctx, sub["line"], link=False)}'
                 f'<a class="self" href="#{sub["id"]}" aria-label="Link to this section">#</a></h2>'
                 f'<div class="prose">{md_html(sub["lines"], sub["line"] + 1, ctx)}</div></section>')
    o.append(prevnext(prev, nxt))
    o.append("</article>")
    return "\n".join(o)


def guide_rows(model):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = "GUIDE.md", None
    rows = []
    for s in model["guide"]["sections"]:
        d = first_sentence(first_para(s["lines"]))
        if len(d) > 170:
            d = d[:169] + "…"
        rows.append(f'<tr><th scope="row"><a href="#{s["id"]}">{inline(s["raw"], ctx, s["line"], link=False)}</a></th>'
                    f'<td>{inline(d, ctx, s["line"], link=False) if d else ""}</td></tr>')
    return rows


def render_guide_home(model):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = "GUIDE.md", None
    g = model["guide"]
    o = ['<article class="page" id="guide"><h1>Guide</h1>']
    if any(x.strip() for x in g["intro"]):
        o.append(f'<div class="prose">{md_html(g["intro"], g["intro_line"], ctx)}</div>')
    o.append(jd_table("Guide pages", ["Page", "Description"], guide_rows(model)))
    o.append("</article>")
    return "\n".join(o)


def find_guide(model, *words):
    for w in words:
        for sec in model["guide"]["sections"]:
            if w in sec["title"].lower():
                return sec["id"], sec["title"]
    return None


def find_group(model, *words):
    for w in words:
        for h in model["headers"]:
            for g in h["groups"]:
                if g["id"] == w or w in g["title"].lower():
                    return g["page"], g["title"]
    return None


def tasks(model):
    ex = {a["name"].split("/")[-1]: (a["id"], a["name"]) for a in model["apps"]}
    spec = [
        ("Blink the LED", [ex.get("01_blink"), find_group(model, "led")]),
        ("Read a button", [ex.get("02_button"), find_group(model, "pins", "pin")]),
        ("Measure a wheel speed", [ex.get("03_wheel_speed"), find_group(model, "counter", "pulse")]),
        ("Read an analog sensor", [ex.get("04_i2c_adc"), find_group(model, "i2c")]),
        ("Send data to the vehicle", [find_guide(model, "channels"), find_group(model, "can-send", "send")]),
        ("Listen to another node", [ex.get("05_two_nodes"), find_group(model, "can-receive", "receive", "listen")]),
        ("Use the GPS or the IMU", [ex.get("06_imu_gps"), ex.get("telemetry_node"), find_guide(model, "drivers")]),
        ("Talk to an I2C, SPI or serial chip", [find_group(model, "i2c"), find_group(model, "spi"),
                                                find_group(model, "uart"), ex.get("07_spi_thermocouple")]),
        ("Test without a board", [find_guide(model, "first 5 minutes"), find_group(model, "sim")]),
        ("Find out why my app does not work", [find_guide(model, "troubleshooting"), find_guide(model, "crashes")]),
    ]
    return [(label, [x for x in ts if x]) for label, ts in spec if any(ts)]


def render_home(model):
    ctx = model["ctx"]
    ctx.path, ctx.self_id = "GUIDE.md", None
    o = ['<article class="page" id="home"><h1>CAN node API documentation</h1>',
         '<p class="lead">Write a small C program for the CAN node. This is the reference for every call the node gives '
         'you, the guide that explains how to use them, and the example apps you can copy. Type in the search box '
         'above to find a function, a message or a topic.</p>',
         '<section class="tasks"><h2 class="band-h">I want to&hellip;</h2><ul class="task-list">']
    for label, ts in tasks(model):
        alts = "".join(f'<a href="#{i}">{esc(t)}</a>' for i, t in ts[1:])
        o.append(f'<li><a class="task" href="#{ts[0][0]}">{esc(label)}</a>'
                 f'{"<span class=alts>" + alts + "</span>" if alts else ""}</li>')
    o.append("</ul></section>")
    o.append(package_tables(model["headers"], model))
    o.append('<section class="pkg"><h2 class="band-h">Guide</h2>' + jd_table("Guide pages", ["Page", "Description"],
                                                                               guide_rows(model)) + "</section>")
    ctx.path = ""
    rows = [f'<tr><th scope="row"><a href="#{a["id"]}"><code>{esc(a["name"])}</code></a></th>'
            f'<td>{inline(a["summary"], ctx, 0)}</td></tr>' for a in model["apps"]]
    o.append('<section class="pkg"><h2 class="band-h">Examples</h2>' + jd_table("Example apps", ["Example", "Description"],
                                                                                 rows) + "</section>")
    o.append("</article>")
    return "\n".join(o)


def render_nav(model):
    ctx = model["ctx"]
    o = ['<p class="nav-title" data-tab="guide">All Pages</p>',
         '<div class="nav-sec" data-tab="guide"><a class="nav-h" href="#guide" data-page="guide">Guide</a><ul>']
    for sec in model["guide"]["sections"]:
        o.append(f'<li><a href="#{sec["id"]}" data-page="{sec["id"]}">{inline(sec["raw"], ctx, 0, False)}</a></li>')
    o.append("</ul></div>")
    o.append('<p class="nav-title" data-tab="api">All Groups</p>')
    for key in ("api", "drivers", "simulator"):
        groups = [gr for h in model["headers"] if section_of(h["path"]) == key for gr in h["groups"]]
        if not groups and key != "api":
            continue
        o.append(f'<div class="nav-sec" data-tab="api"><a class="nav-h" href="#{key}" data-page="{key}">{SECTIONS[key]}</a><ul>')
        for gr in groups:
            fns = "".join(f'<li><a href="#{it["id"]}">{esc(shown_name(it, model))}</a></li>' for it in gr["items"])
            o.append(f'<li class="grp"><a href="#{gr["page"]}" data-page="{gr["page"]}">{esc(gr["title"])}</a>'
                     f'<ul class="fns">{fns}</ul></li>')
        o.append("</ul></div>")
    o.append('<p class="nav-title" data-tab="examples">All Examples</p>'
             '<div class="nav-sec" data-tab="examples"><a class="nav-h" href="#examples" data-page="examples">Examples</a><ul>')
    for a in model["apps"]:
        o.append(f'<li><a href="#{a["id"]}" data-page="{a["id"]}">{esc(a["name"])}</a></li>')
    o.append("</ul></div>")
    return "\n".join(o)


def render_index_page(model):
    ctx = model["ctx"]
    ctx.self_id = None
    gtitle = {g["id"]: g for h in model["headers"] for g in h["groups"]}
    ents = []   # (name, html of the name, label, where, summary html, id)

    def add(name, namehtml, label, where, summ):
        ents.append((name, namehtml, label, where, summ))

    for h in model["headers"]:
        for g in h["groups"]:
            add(g["title"], f'<a href="#{g["page"]}">{esc(g["title"])}</a>', "Group", f"package <code>{esc(Path(h['path']).name)}</code>",
                inline(first_sentence(split_summary(g["text"])[0]), ctx, 0, link=False) if g["text"] else "")
    for it in model["items"]:
        g = gtitle.get(it["group"])
        where = f'<a href="#{g["page"]}">{esc(g["title"])}</a>' if g else ""
        summ = inline(summary_of(it), ctx, 0, link=False)
        if is_func(it):
            add(it["name"], func_cell(it, ctx), "Function", where, summ)
        else:
            lab = "Constant" if is_const(it) else "Type"
            add(it["name"], f'<code><a href="#{it["id"]}">{esc(it["name"])}</a></code>', lab, where, summ)
        for m in it["members"]:
            lab = "Enum constant" if it["kind"] == "enum" else "Field"
            kw = "enum" if it["kind"] == "enum" else "struct"
            add(m["name"], f'<code><a href="#{m["id"] or it["id"]}">{esc(m["name"])}</a></code>', lab,
                f'{kw} <a href="#{it["id"]}"><code>{esc(it["name"])}</code></a>', inline(m["doc"] or "", ctx, 0, link=False))
    ents.sort(key=lambda e: (e[0].lower(), e[0]))
    by = {}
    for e in ents:
        c = next((ch for ch in e[0].upper() if ch.isalnum()), "#")
        by.setdefault(c if c.isalpha() else "#", []).append(e)
    letters = sorted(by)
    bar = " ".join(f'<a href="#index-{slug_id(c) or "other"}">{c}</a>' for c in letters)
    o = ['<article class="page" id="index"><h1>Index</h1>', f'<nav class="letters" aria-label="Letters">{bar}</nav>']
    for c in letters:
        lid = slug_id(c) or "other"
        o.append(f'<section class="idx" id="index-{lid}"><h2 class="band-h">{c}</h2>')
        cur, opened = None, False
        for name, nh, lab, where, summ in by[c]:
            parts = name.lower().split("_")
            key = "_".join(parts[:2]) if c == "N" and parts[0] == "node" and len(parts) >= 3 else ""
            if c == "N" and (key != cur or not opened):
                if opened:
                    o.append("</dl>")
                if key:
                    o.append(f'<h3 id="index-n-{slug_id(key)}">{esc(key)}</h3>')
                o.append('<dl class="idx-list">')
                cur, opened = key, True
            elif not opened:
                o.append('<dl class="idx-list">')
                opened = True
            o.append(f'<dt>{nh} - {lab}{" in " + where if where else ""}</dt><dd>{summ}</dd>')
        if opened:
            o.append("</dl>")
        o.append("</section>")
    o.append("</article>")
    return "\n".join(o)


def render_help_page(model):
    return """<article class="page" id="help"><h1>Help</h1>
<div class="prose">
<h2 class="band-h">How these pages are organised</h2>
<p>The <strong>Overview</strong> lists everything. <strong>API</strong> is the reference: each header is a package, and
each group in it (I2C, Pins, ...) is one page with a summary of its types, constants and functions, then the details.
<strong>Guide</strong> explains how to write an app, one page per topic. <strong>Examples</strong> are complete apps with
their source. <strong>Index</strong> lists every name, A to Z.</p>
<p>The left column lists the pages of the current part. On a phone it hides behind the Menu button. On an API page
the thin row under the bar jumps to the summary or the details of the types, constants and functions.</p>
<h2 class="band-h">Search</h2>
<p>The search box is at the right of the bar and searches everything on the page: function names, descriptions,
parameters, the guide (also the log messages in its tables) and the examples. Type a few words; all of them must match,
and a word can be the start of a longer one. A wrong letter in a long word is forgiven. If you paste a log line and no
page has all its words, the closest pages are shown.</p>
<table class="jd keys"><caption><span>Keys</span></caption><thead><tr><th scope="col">Key</th><th scope="col">Does</th></tr></thead><tbody>
<tr><th scope="row"><kbd>/</kbd> or <kbd>Ctrl</kbd>+<kbd>K</kbd></th><td>Jump to the search box.</td></tr>
<tr><th scope="row"><kbd>&darr;</kbd> <kbd>&uarr;</kbd></th><td>Move through the results.</td></tr>
<tr><th scope="row"><kbd>Enter</kbd></th><td>Open the selected result.</td></tr>
<tr><th scope="row"><kbd>Esc</kbd></th><td>Close the results.</td></tr>
</tbody></table>
<h2 class="band-h">Build these docs</h2>
<p>Run <code>./node docs</code> in the repository. It writes <code>build/docs/index.html</code>, one file that works
offline, and opens it. <code>./node docs --no-open</code> only builds. <code>./node check</code> also checks the doc
comments and compiles every example in them.</p>
<h2 class="band-h">Where the text comes from</h2>
<p>The API pages are made from the doc comments in the headers (<code>harness/Inc/node_api.h</code>,
<code>harness/sim/sim.h</code> and <code>drivers/&lt;name&gt;/&lt;name&gt;.h</code>). The guide is <code>GUIDE.md</code>. The
example pages show the files in <code>apps/starter</code>, <code>apps/examples</code> and <code>apps/telemetry_node</code>.
To change a page, change that source and build again.</p>
</div></article>"""


def build_index(model):
    idx = []
    for h in model["headers"]:
        for g in h["groups"]:
            idx.append({"i": g["page"], "k": "group", "n": g["title"], "s": "", "b": plain_text("\n".join(g["text"])),
                        "p": SECTIONS[section_of(h["path"])]})
    for it in model["items"]:
        doc = it["doc"]
        if not doc:
            continue
        summary, rest = split_summary(doc["text"])
        body = [plain_text("\n".join(rest))]
        body += [f'{p["name"]} {plain_text(p["text"])}' for p in doc["params"]]
        if doc["ret"]:
            body.append(plain_text(doc["ret"]["text"]))
        body += [plain_text(nt["text"]) for nt in doc["notes"]]
        body += [c["code"] for c in doc["codes"] if not c["inline"]]
        idx.append({"i": it["id"], "k": it["kind"], "n": it["name"], "s": plain_text(summary),
                    "b": " ".join(x for x in body if x), "p": ""})
        for m in it["members"]:
            idx.append({"i": m["id"] or it["id"], "k": "value" if it["kind"] == "enum" else "member",
                        "n": m["name"], "s": plain_text(m["doc"] or ""), "b": "", "p": it["name"]})
    for sec in model["guide"]["sections"]:
        idx.append({"i": sec["id"], "k": "guide", "n": sec["title"], "s": "", "b": plain_text("\n".join(sec["lines"])),
                    "p": ""})
        for sub in sec["subs"]:
            idx.append({"i": sub["id"], "k": "guide", "n": sub["title"], "s": "",
                        "b": plain_text("\n".join(sub["lines"])), "p": sec["title"]})
    for a in model["apps"]:
        idx.append({"i": a["id"], "k": "example", "n": a["name"], "s": plain_text(a["summary"]),
                    "b": plain_text("\n".join(a["desc"])) + " " + " ".join(a["calls"]), "p": ""})
    return idx


def git_info(root):
    def git(*args):
        try:
            r = subprocess.run(["git", "-C", str(root)] + list(args), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                               text=True)
            return r.stdout.strip() if r.returncode == 0 else ""
        except FileNotFoundError:
            return ""
    h = git("rev-parse", "--short", "HEAD")
    if not h:
        return "an unknown version"
    return h + (" + local changes" if git("status", "--porcelain", "--untracked-files=no") else "")


def build(root=DEFAULT_ROOT):
    """Build the page. Returns (html, counts, problems, model); the problems are the ones found by parsing."""
    model = load(root)
    ctx = model["ctx"]
    pages = [render_home(model)]
    for sec in ("api", "drivers", "simulator"):
        if sec == "api" or any(section_of(h["path"]) == sec for h in model["headers"]):
            pages.append(render_section_page(sec, model))
    pages += [render_group_page(g, model) for h in model["headers"] for g in h["groups"]]
    pages.append(render_guide_home(model))
    secs = model["guide"]["sections"]
    for k, sec in enumerate(secs):
        prev = (secs[k - 1]["id"], secs[k - 1]["title"]) if k else ("guide", "Guide")
        nxt = (secs[k + 1]["id"], secs[k + 1]["title"]) if k + 1 < len(secs) else None
        pages.append(render_guide_page(sec, model, prev, nxt))
    pages.append(render_examples_page(model))
    apps = model["apps"]
    for k, a in enumerate(apps):
        prev = (apps[k - 1]["id"], apps[k - 1]["name"]) if k else ("examples", "Examples")
        nxt = (apps[k + 1]["id"], apps[k + 1]["name"]) if k + 1 < len(apps) else None
        pages.append(render_example(a, model, prev, nxt))
    pages.append(render_index_page(model))
    pages.append(render_help_page(model))
    nav = render_nav(model)
    index = build_index(model)
    problems = list(dict.fromkeys(ctx.problems + check_docs(model)))
    tpl = (TOOLS_DIR / "docs_template.html").read_text()
    footer = f"Built from {git_info(root)}, {date.today().isoformat()}. One file, works offline."
    data = json.dumps(index, separators=(",", ":")).replace("<", "\\u003c").replace("\u2028", "\\u2028")
    out = (tpl.replace("@@NAV@@", nav).replace("@@FOOTER@@", esc(footer)).replace("@@INDEX@@", data)
           .replace("@@PAGES@@", "\n".join(pages)))
    counts = {"api": sum(1 for it in model["items"] if it["doc"]), "groups": sum(len(h["groups"]) for h in model["headers"]),
              "guide": len(model["guide"]["sections"]), "examples": len(model["apps"]), "index": len(index),
              "bytes": len(out.encode())}
    return out, counts, problems, model


def check(root=DEFAULT_ROOT):
    """Everything the docs need to be right. Returns (problems, counts); problems are 'path:line: message'."""
    _, counts, problems, model = build(root)
    codes = all_codes(model)
    more, ok = compile_examples(root, codes, [h["path"] for h in model["headers"]])
    counts["compiled"], counts["codes"] = ok, len(codes)
    return problems + more, counts


def write(root=DEFAULT_ROOT):
    """Build and write build/docs/index.html. Returns (path, counts, problems)."""
    out, counts, problems, _ = build(root)
    dest = root / "build" / "docs" / "index.html"
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(out)
    return dest, counts, problems
