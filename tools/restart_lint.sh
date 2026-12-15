#!/bin/sh
# restart_lint.sh - no restart field is assigned outside the files that build or load a tune.
#
# A restart field (CE_CFG_RESTART in ce_cfg.h, CE_P2_<AREA>_RESTART in ce_p2_<area>.h) changes
# the structure the engine runs on; ce_tune applies an edit to one only with the engine stopped
# (docs/TUNE_LAYOUT.md). Code that assigns one directly, while the engine runs, breaks that
# invariant. The only places that may: the tune's own files (ce_cfg*.c: defaults, decode;
# ce_tune.c: the codec and the restart apply), the presets (ce_presets.c and the rusEFI engine
# types of ce_etype.c and ce_etype_p2.c, run with the engine stopped) and the area defaults (ce_p2_*.c, building a factory tune). The board files fill a
# factory tune before it is loaded and are listed too. Everything else must go through
# ce_tune_set. Run by ./build.sh test; prints each offending line and exits 1.
set -e
cd "$(dirname "$0")/.."

names=$(
    {
        sed -n '/#define CE_CFG_RESTART(X)/,/^$/p' src/core/ce_cfg.h
        # an area's list continues over the lines that end in a backslash
        sed -n '/#define CE_P2_[A-Z0-9]*_RESTART(X)/,/[^\\]$/p' src/core/ce_p2_*.h
        # the restart BITs (a bit of its own byte)
        sed -n '/#define CE_P2_[A-Z0-9]*_RESTART_BITS(X)/,/[^\\]$/p' src/core/ce_p2_*.h
        sed -n '/#define CE_P4_RESTART(X)/,/[^\\]$/p' src/core/ce_p4_second.h
    } | grep -o 'X([A-Za-z0-9_]*)' | sed 's/^X(//; s/)$//' | grep -vx name | sort -u
)
if [ -z "$names" ]; then
    echo "restart_lint: no restart fields found" >&2
    exit 1
fi
# the lists must name exactly the fields the generated header flags as restart (a list that
# was not read, or a name that is not a field, shows here)
gen=$(grep -c 'define CE_RESTART_[A-Za-z0-9_]* (1)' src/core/ce_cfg_gen.h)
have=$(echo "$names" | wc -l | tr -d ' ')
if [ "$gen" != "$have" ]; then
    echo "restart_lint: the lists name $have restart fields, ce_cfg_gen.h flags $gen" >&2
    exit 1
fi
alt=$(echo "$names" | tr '\n' '|' | sed 's/|$//')

bad=0
for f in $(find src -name '*.c' -o -name '*.h' | sort); do
    case $f in
        src/core/ce_cfg*.c|src/core/ce_tune.c|src/core/ce_presets.c|src/core/ce_etype.c|src/core/ce_etype_p2.c|src/core/ce_p2_*.c|src/core/ce_p4_second.c) continue ;;
        src/core/ce_cfg_gen.h) continue ;;
        src/boards/*) continue ;;
    esac
    # c->name, cfg->name, cfg.name (the platform's static ce_cfg), ->cfg->name or (cast)->name, optional
    # [index], then an assignment, compound assignment or ++/--. A pointer under any other name
    # (k->trigger_type = 2) is an alias and is NOT caught: take the tune as c or cfg.
    if grep -nE "CE_SETB\\([^,]*, *($alt) *," "$f" | sed "s|^|$f:|" | grep .; then
        bad=1
    fi
    if grep -nE "((\\<c|\\<cfg|\\<tc|\\<tune->c|->cfg)(->|\\.)|\\)->)($alt)(\\[[^]]*\\])? *(=[^=]|[-+*/|&^]=|<<=|>>=|\\+\\+|--)" "$f" |
        sed "s|^|$f:|" | grep .; then
        bad=1
    fi
done
if [ "$bad" != 0 ]; then
    echo "restart_lint: a restart field is assigned outside the tune's own files (use ce_tune_set)" >&2
    exit 1
fi
echo "restart_lint: ok ($(echo "$names" | wc -l | tr -d ' ') restart fields)"
