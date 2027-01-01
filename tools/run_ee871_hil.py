"""Tests an EE871 on a board over its console. Usage: python tools/run_ee871_hil.py --help

The board runs examples/01_basic_bringup_cli or examples/idf/basic_bringup. docs/EE871_E2_HIL_RUNNER.md says what to wire and how to start.
"""
import sys

from testkit import BASE, main, row

COMMANDS = BASE + [
    row("init", "-", "setting"), row("end", "-", "setting"), row("recover", "-", "setting"), row("invalidate", "-", "setting"), row("resync", "-", "setting"),
    row("addr"), row("addr", "<0..7>"), row("clock", "<100..995>"), row("retries", "<0..3>"),
    row("health"), row("settings"), row("caps"), row("operation"), row("bounds"),
    row("read", "-", "read"), row("read fast", "-", "read"), row("unchecked", "-", "read"), row("flags", "-", "read"), row("error", "-", "read"),
    row("probe", "<0..7>", "read"), row("scan", "-", "read"), row("info", "-", "read"), row("features", "-", "read"),
    row("config", "-", "read"),
    row("interval", "-", "read"), row("interval", "<15.0..3600.0>", "stored"), row("factor", "-", "read"), row("factor", "<-128..127>", "stored"),
    row("filter", "-", "read"), row("filter", "<0..255>", "stored"), row("mode", "-", "read"), row("mode", "<0..3>", "stored"),
    row("partname", "-", "read"), row("partname", "<name:text 16>", "stored"), row("partname hex", "<data:hex 16..16>", "stored"),
    row("setaddr", "-", "read"), row("setaddr", "<0..7>", "address"),
    row("offset", "-", "read"), row("offset", "<-32768..32767>", "stored"), row("gain", "-", "read"), row("gain", "<0..65535>", "stored"),
    row("calpoints", "-", "read"), row("calpoints", "<lower:0..65535> <upper:0..65535>", "stored"),
    row("date co2", "-", "read"), row("date co2", "<year:0..99> <month:1..12> <day:1..31>", "stored"),
    row("date global", "-", "read"), row("date global", "<year:0..99> <month:1..12> <day:1..31>", "stored"),
    row("autoadjust", "-", "read"), row("autoadjust start", "-", "stored"),
    row("reg", "<0..255>", "read"), row("reg dump", "<start:0..255> <count:1..256>", "read"), row("reg write", "<addr:0..255> <value:0..255>", "stored"),
    row("pointer", "<0..255>", "read"), row("control", "<0..15>", "read"), row("word", "<low:0..15> <high:0..15>", "read"), row("tx", "<control:text 4>", "read"),
    row("levels"), row("pins", "-", "read"), row("listen", "<10..10000>", "read"), row("speeds", "-", "read"), row("trace"), row("busreset", "-", "bus"),
    row("selftest", "-", "read"), row("stress", "<1..100000>", "read"), row("stress mix", "<1..20000>", "read"),
]
NO_ERROR = dict(fields=dict(co2_error="no"))
CALL_MS = 30000             # limit of a command of the console that becomes a job by itself
DRIVER = dict(state=["status", "settings"])
DRIVER_BACK = ["addr {next_addr}", "clock {next_clock_us}", "retries {next_retries}", "init"]
# The probe may change these places by itself: the code of its last error, and the byte that says if an auto adjustment runs. Nobody has compared
# all 256 bytes of a real probe yet, so a good one can show that more belong here
CHANGE_ALONE = (0xC1, 0xD9)


# ---------------------------------------------------------------- steps
def ask(command, code="OK", more=None, **fields):
    return dict(command=command, limit_ms=CALL_MS, expect=dict(code=code, fields=fields), **more or {})


def refused(code, *commands):
    return [ask(command, code) for command in commands]


def put(command, **after):
    """A command that stores, and the settings that must then differ."""
    return dict(command=command, expect=dict(effect="changed"), after=after, limit_ms=CALL_MS)


def job(command, limit_ms=CALL_MS, **fields):
    return dict(command=command, job=True, limit_ms=limit_ms, expect=dict(fields=fields))


# ---------------------------------------------------------------- the plan
def plan(bench):
    who, others = bench["probe"], [int(x["addr"], 0) for x in bench["other_devices"]]
    here = int(who["start_addr"])
    silent = next((a for a in range(7, -1, -1) if a not in [here, *others]), None)
    can = {name: value for name, value in who.items() if name not in ("start_addr", "group", "subgroup")}

    def has(byte, bits):
        return bool(int(who[byte], 16) & bits)

    def read_frame(answer, saved):
        """Control byte, value and checksum, and the value is the low byte of the group."""
        data = bytes.fromhex(answer["bytes"])
        good = len(data) == 3 and data[1] == int(who["group"], 16) & 0xFF and (answer["acks"], answer["pec"]) == ("aan", "ok")
        return None if good else f"{answer} is not the group {who['group']}"

    def in_deciseconds(answer, saved):
        value, shown = int.from_bytes(bytes.fromhex(answer["data"]), "little"), int(saved["interval"]["interval_ds"])
        return None if value == shown else f"the bytes say {value}, interval says {shown}"

    def co2(answer, saved):
        """A word is one of the two CO2 values."""
        low, high = bench.get("ranges", {}).get("co2_ppm", [0, 65535])
        value = int(answer["value"], 16)
        return None if low <= value <= high else f"{value} ppm, {low} to {high} wanted"

    def unchanged(answer, saved):
        """All 256 bytes are as in the first dump, not only the settings."""
        old, now = (bytes.fromhex("".join(dump[f"data.{i}"] for i in range(16))) for dump in (saved["memory"], answer))
        return ", ".join(f"0x{i:02x} was {a:02x} and is {b:02x}" for i, (a, b) in enumerate(zip(old, now)) if a != b and i not in CHANGE_ALONE) or None

    def stored(place, field, values, command, during=(), **more):
        """Write a value, look at it, put the old one back."""
        return dict(id=place, kind="write", field=field, test_values=values, place=place, limit_ms=CALL_MS, set={field: command},
                    during=[*during, ask("operation", driver_effect="verified", result="OK")], **more)

    def together(name, names, values, restore):
        """One command writes several values. Two writes, so that one of them differs from the old values."""
        return dict(id=name, kind="check", place=name, restore=restore, steps=[
            step for some in values for step in (put(f"{name} {' '.join(some)} confirm", **dict(zip(names, some))), ask(name, **dict(zip(names, some))))])

    def date(name, first):
        """The old bytes need not be a date, so they go back one by one."""
        names = [f"{name.split()[1]}_{part}" for part in ("year", "month", "day")]
        return together(name, names, [("26", "12", "31"), ("27", "1", "2")], [f"reg write {hex(first + i)} {{{field}}} confirm" for i, field in enumerate(names)])

    # setting: (the probe has it, its cases, a command that the driver must refuse if the probe has it not)
    settings = {
        "interval": (has("functions", 0x10), [stored("interval", "interval_ds", ["305", "612"], "interval {interval_ds:1} confirm", [
            ask("interval", more=dict(save="interval")), ask("reg dump 0xc6 2", more=dict(judge=in_deciseconds))])], "interval 30.0 confirm"),
        "factor": (has("functions", 0x20), [stored("factor", "factor", ["2", "-3"], "factor {factor} confirm")], "factor 2 confirm"),
        "filter": (has("functions", 0x40), [stored("filter", "filter", ["1", "2"], "filter {filter} confirm")], "filter 1 confirm"),
        "mode": (has("modes", 0x03), [stored("mode", "mode", ["0", "1" if has("modes", 0x01) else "2"], "mode {mode} confirm")], "mode 1 confirm"),
        "offset": (has("adjust", 0x08), [stored("offset", "offset_ppm", ["25", "-300"], "offset {offset_ppm} confirm")], "offset 25 confirm"),
        "gain": (has("adjust", 0x08), [stored("gain", "gain", ["32000", "33000"], "gain {gain} confirm")], "gain 32000 confirm"),
        "calpoints": (has("points", 0x08), [together("calpoints", ["lower_ppm", "upper_ppm"], [("400", "2000"), ("500", "1900")], ["calpoints {lower_ppm} {upper_ppm} confirm"])],
                      "calpoints 400 2000 confirm"),
        "date global": (has("global_date", 0x01), [date("date global", 0x80)], "date global 26 12 31 confirm"),
        "date co2": (has("co2_date", 0x08), [date("date co2", 0x8C)], "date co2 26 12 31 confirm"),
        "partname": (has("functions", 0x02), [
            stored("partname", "part_hex", ["48494c2d74657374206100ff00000001", "48494c2d74657374206200ff00000002"], "partname hex {part_hex} confirm"),
            dict(id="bytes of partname", kind="check", place="partname", set=dict(part_hex="partname hex {part_hex} confirm"), steps=[
                put("partname HIL probe 1 confirm", part_hex="48494c2070726f626520310000000000"), ask("partname", part_name="HIL probe 1"),
                put("reg write 0xb0 0x68 confirm", part_hex="68494c2070726f626520310000000000"), ask("reg 0xb0", value="0x68")])], "partname HIL probe 1 confirm"),
    }
    missing = [name for name, (is_there, _, _) in settings.items() if not is_there]
    refusals = [settings[name][2] for name in missing] + (["autoadjust start confirm"] if not has("special", 0x01) else [])
    cases = [case for is_there, some, _ in settings.values() if is_there for case in some]
    not_tested = [("color", "only changes the text for people"),
                  ("values of the CO2 sensor in an error", "the probe cannot be told to have one"),
                  ("clock stretching of the probe", "needs a scope to see it")]
    not_tested += [("autoadjust start", "nothing can stop or undo it, and it takes minutes")] * has("special", 0x01)
    not_tested += [(f"setting {name}", "this probe does not have it, only its refusal is tested") for name in missing]
    nobody = []
    if silent is None:
        not_tested.append(("an address without a probe, and a new address", "all 8 addresses are in use"))
    else:
        nobody = [ask(f"probe {silent}", "NACK"), ask(f"tx 0x{0x11 | silent << 1:02x}", acks="n", pec="none")]
        address = dict(id="address", kind="check", place="address", free_address=dict(command=f"probe {silent}", expect=dict(code="NACK")))
        if has("functions", 0x04):
            # some probes take the new address at once, others at the next start, and the driver follows
            cases += [dict(address, set=dict(stored_addr="setaddr {stored_addr} confirm"), steps=[
                          put(f"setaddr {silent} confirm", stored_addr=str(silent)), ask("setaddr", stored_addr=str(silent))]),
                      dict(id="old address", kind="check", steps=[ask("status", addr=str(here), dirty="no"), ask("probe", **who), ask(f"probe {silent}", "NACK")])]
        else:
            cases.append(dict(address, writes=0, command=f"setaddr {silent} confirm", expect=dict(code="NOT_SUPPORTED")))
            not_tested.append(("a new address", "this probe does not have it, only its refusal is tested"))

    return dict(
        library="EE871-E2", chip="EE871", start_writes="none", commands=COMMANDS, config=dict(read=["config"]), not_tested=not_tested,
        not_restorable=["counters of health", "last flash write of the driver"],
        cases=[
            # nobody has to start the ESP32 again before a run, so the driver may still know an error and a write of the run before. A good read ends DEGRADED
            dict(id="start", kind="check", steps=[
                ask("reg 7", value=who["functions"]), ask("status", state="READY", addr=str(here), dirty="no"), ask("settings", low_us="100", high_us="100", retries="0"),
                ask("addr", addr=str(here), used=str(here)), ask("health", state="READY", dirty="no"),
                ask("caps", functions=who["functions"], modes=who["modes"], special=who["special"]), ask("operation"), ask("bounds")]),
            dict(id="identity", kind="check", steps=[
                ask("features", **can), ask("info", group=who["group"], subgroup=who["subgroup"]),
                ask(f"probe {here}", addr=str(here)), job("scan", found=str(1 + len(others))), job("speeds", good="6"), *nobody]),
            dict(id="bytes", kind="check", steps=[
                ask("reg 7", value=who["functions"]), ask("reg dump 7 3", data="".join(who[name][2:] for name in ("functions", "modes", "special"))),
                ask("reg 198", more=dict(save="byte 198")), ask("reg 0198", more=dict(same="byte 198")), ask("reg 0xc6", more=dict(same="byte 198")),
                ask("reg dump 0 256", more=dict(save="memory")), ask("word 1 4", value=who["group"]), ask("control 1", value="0x" + who["group"][4:]), ask("control 2", value=who["subgroup"]),
                # the probe keeps the pointer until the next custom read, so that one comes at once
                ask("pointer 7"), ask(f"tx 0x{0x51 | here << 1:02x}", acks="aan", pec="ok"), ask(f"tx 0x{0x11 | here << 1:02x}", more=dict(judge=read_frame)), ask("trace")]),
            # the driver reads interval and filter of every probe
            dict(id="settings", kind="check", steps=[ask(name, "OK" if is_there or name in ("interval", "filter") else "NOT_SUPPORTED") for name, (is_there, _, _) in settings.items()] + [
                ask("setaddr", stored_addr=str(here)), ask("autoadjust", adjusting="no") if has("special", 0x01) else ask("autoadjust", "NOT_SUPPORTED")]),
            dict(id="wires", kind="check", steps=[
                ask("levels", clock="high", data="high"), ask("pins", clock_pulled="low", data_pulled="low"), ask("probe", **who), job("listen 100", 5000, clock_edges="0", data_edges="0")]),
            dict(id="wrong words", kind="check", place="nothing", writes=0, steps=[
                *refused("BAD_ARGUMENT", "interval 14.9 confirm", "interval 3600.1 confirm", "factor 128 confirm", "mode 4 confirm", "gain 65536 confirm", "offset -32769 confirm",
                         "calpoints 400 confirm", "date co2 26 13 1 confirm", "partname hex 00 confirm", "partname 12345678901234567 confirm", "reg write 0xc0 1 confirm",
                         "reg write 0xd9 1 confirm", "reg write 256 0 confirm", "reg 256", "reg -1", "reg dump 255 2", "probe 8", "addr 8", "tx 11", "tx 0x1", "tx 0x1g"),
                *refused("CONFIRM_MISSING", "interval 30.0", "partname HIL", "reg write 0xb0 1", "autoadjust start"),
                *refused("UNKNOWN_COMMAND", "stress_extra 5", "readfast")]),
            dict(id="cancel", kind="check", command="stress mix 10000", job=True, limit_ms=CALL_MS + 10000 * 4000, cancel_ms=500, expect=dict(code="CANCELLED")),
            # up to 10 s after power on the status says error and the value is 0
            dict(id="warm up", kind="check", steps=[dict(command="flags", until=dict(co2_error="no"), tries=15, wait_ms=1000), ask("error", "OK" if has("functions", 0x80) else "NOT_SUPPORTED")]),
            # A healthy probe refused 11 of 480 fast values (2.3 %), read once a minute, and no average or status byte. After a refused fast value the
            # runner may ask again, but in 1 % of the cycles at most. With 2.3 % this case fails. Nobody knows the rate at one read each 2 s
            dict(id="co2", kind="soak", cycles=1000, cycle_ms=2000, cycle=[
                dict(command="read", expect=NO_ERROR, measured=["co2_ppm"]), dict(command="read fast", again="NACK", expect=NO_ERROR, measured=["co2_ppm"]),
                dict(command="flags", expect=NO_ERROR), dict(command="control 7", expect=dict(fields=dict(value="0x00")))]),
            dict(id="stop and start", kind="check", **DRIVER, own=["state"], restore=["init"], steps=[
                ask("end"), ask("probe", **who), *refused("NOT_INITIALIZED", "interval", "config", "reg 0", "recover"), ask("status", state="UNINIT"),
                ask("init"), ask("status", state="READY"), ask("init"), ask("recover"), ask("probe", **who)]),
            dict(id="unknown probe", kind="check", **DRIVER, own=["state"], restore=["recover"], steps=[
                ask("invalidate"), *refused("STATE_UNKNOWN", "caps", "factor", "autoadjust"), ask("reg 7", value=who["functions"]),
                ask("recover"), ask("caps", functions=who["functions"]), job("resync", 300000)]),
            dict(id="driver settings", kind="check", **DRIVER, own=["state", "addr", "low_us", "high_us", "retries", "next_addr", "next_clock_us", "next_retries"], restore=DRIVER_BACK, steps=[
                ask("clock 250"), ask("retries 2"), ask("init"), ask("settings", low_us="250", high_us="250", retries="2"), ask("probe", **who),
                # a retry of the driver hides a refused read
                ask("unchecked", more=dict(measured=["fast_ppm", "average_ppm"])), ask("word 0xc 0xd", more=dict(judge=co2)), ask("word 0xe 0xf", more=dict(judge=co2)),
                *([ask(f"addr {silent}"), ask("init", "NACK"), ask(f"addr {here}"), ask("init")] if nobody else []),
                job("selftest", missing=str(len(set(missing) - {"interval", "filter"}) + [has("special", 0x01), has("functions", 0x01), has("functions", 0x80)].count(False))),
                job("stress 300", CALL_MS + 300 * 800, ok="300", failed="0"), job("stress mix 240", CALL_MS + 240 * 4000, ok="240", failed="0"),
                ask("health", state="READY", failures="0", last_error="OK", cleanup_error="OK", exhausted="0", nacks=[0, 10])]),
            dict(id="bus reset", kind="check", steps=[ask("busreset confirm"), ask("probe", **who)]),
            *([dict(id="refused writes", kind="check", place="nothing", writes=0, steps=refused("NOT_SUPPORTED", *refusals))] if refusals else []),
            *cases,
            dict(id="memory", kind="check", command="reg dump 0 256", limit_ms=CALL_MS, same="memory", free=[f"data.{i}" for i in range(16)], judge=unchanged),
        ],
    )


if __name__ == "__main__":
    sys.exit(main(dict(normal=plan), __file__))
