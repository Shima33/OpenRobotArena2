"""Exports AI/Bindings.py and AI/Teams.txt into the engine's own TSV data files.

Usage: python export_ai_data.py <game_dir> <out_data_dir>

Writes:
  teams.tsv         index, name, catchphrase, logo (path relative to game dir)
  bot_bindings.tsv  team, bot, name, ai, nose (radians), invertible, tuning values, weapons, extra "key=value;..." params
Bindings are keyed by the in-game robot name, which is matched to the AI/TeamN/BotM.bot files.
"""
import math
import os
import re
import sys

PARAMS = ["radius", "topspeed", "throttle", "turn", "turnspeed", "range"]
KNOWN = set(PARAMS) | {"nose", "invertible", "weapons"}


def parse_teams(path):
    lines = [l.rstrip("\r\n") for l in open(path, encoding="latin-1")]
    teams, i = [], 0
    while i < len(lines):
        m = re.match(r"index (\d+)", lines[i])
        if m:
            name, phrase, logo = lines[i + 1].strip(), lines[i + 2].strip().strip('"'), lines[i + 3].strip()
            teams.append((int(m.group(1)), name, phrase, logo.replace("\\", "/")))
            i += 4
        else:
            i += 1
    return teams


def bot_name(path):
    with open(path, encoding="latin-1") as f:
        f.readline()  # version
        return f.readline().split(":", 1)[1].strip()


def norm(s):
    return re.sub(r"[^a-z0-9]", "", s.lower())


def parse_bindings(path):
    text = open(path, encoding="latin-1").read()
    out = []
    for m in re.finditer(r'list\.append\(\s*\(\s*"([^"]*)"\s*,\s*"([^"]*)"\s*,\s*(\{.*?\})\s*\)\s*\)', text, re.S):
        d = eval(m.group(3), {"math": math, "__builtins__": {}})
        out.append((m.group(1), m.group(2), d))
    return out


def main():
    game, out = sys.argv[1], sys.argv[2]
    ai = os.path.join(game, "AI")
    teams = parse_teams(os.path.join(ai, "Teams.txt"))
    with open(os.path.join(out, "teams.tsv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("# index\tname\tcatchphrase\tlogo\n")
        for t in teams:
            f.write("%d\t%s\t%s\t%s\n" % t)

    bots = {}  # normalised name -> (team, bot)
    for team in range(len(teams)):
        for b in range(6):
            p = os.path.join(ai, "Team%d" % team, "Bot%d.bot" % b)
            if os.path.exists(p):
                bots[norm(bot_name(p))] = (team, b)
    rows, unmatched = {}, []
    for name, aiclass, d in parse_bindings(os.path.join(ai, "Bindings.py")):
        key = norm(name)
        if key not in bots:
            unmatched.append(name)
            continue
        rows[bots[key]] = (name, aiclass, d)  # a later binding for the same robot overrides an earlier one
    rows = sorted(((k,) + v for k, v in rows.items()), key=lambda r: r[0])
    with open(os.path.join(out, "bot_bindings.tsv"), "w", encoding="utf-8", newline="\n") as f:
        f.write("# team\tbot\tname\tai\tnose\tinvertible\t" + "\t".join(PARAMS) + "\tweapons\textra\n")
        for (team, bot), name, aiclass, d in rows:
            vals = [repr(float(d[p])) if p in d else "" for p in PARAMS]
            weapons = ",".join(str(w) for w in d.get("weapons", ()))
            extra = ";".join("%s=%s" % (k, d[k]) for k in sorted(d) if k not in KNOWN)
            f.write("%d\t%d\t%s\t%s\t%r\t%d\t%s\t%s\t%s\n" % (team, bot, name, aiclass, float(d.get("nose", 0.0)),
                                                               1 if d.get("invertible") else 0, "\t".join(vals), weapons, extra))
    print("%d teams, %d bindings, %d bots without binding" % (len(teams), len(rows), len(bots) - len(rows)))
    for n in unmatched:
        print("binding has no bot:", n)


main()
