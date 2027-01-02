#!/usr/bin/env python3
"""Mutation test of the RTL: does the regression notice every small change of the hardware?

    python3 mutation_test.py [-k text] [-f file] [-j jobs] [--sample n] [--list]

The changes are not chosen by hand: every operator, condition, constant, bit select and register assignment of src/ is changed, one at a time
(OPERATORS below), and every condition of an `&&` or `||` is left out; signals are taken for others of the same width, and neighbours in a `{a, b}` are exchanged; a wire gets its value a clock too late; whatever belongs to one of the two threads or lanes is taken from the other one; and every port of every instance is tied to 0 and to 1.  The tests run until the first one fails.  A change that nobody notices is either in EQUIVALENT, with the reason why it
makes no difference, or it is a hole in the tests and the exit code is 1.  What does not compile is no evidence and is counted by itself.

Adapted from tb_itch/mutation_test.py of the fpga-pipeline library: a copy of the RTL for every change, so that the repository is never
modified; the unchanged design has to pass first, under the same conditions; an undecided run is never counted as noticed.
"""
import argparse
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed

TB = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(TB), "src")
TIMEOUT_S = int(os.environ.get("MUTATION_TIMEOUT", "1200"))

# The tests for a file, those that find most first: arguments of run.py
RANDOM = [("core", "random_programs", str(i)) for i in range(1, 5)]
CORE = [RANDOM[0], ("core", "directed.*", "0"), *RANDOM[1:], ("random", "test_boards", "1")]


def units(*names):
    return [("units", f"test_{t}", s) for s in "12" for t in names]


LEARNER, HUNTER = units("corner_values", "a_busier_pin_at_the_same_time", "learner_soak", "signals", "very_slow_signals"), units("hunter_soak", "every_crc_is_found")
DPLL, SHARED = units("ticks_come_when_they_are_due", "an_edge_sets_the_phase_in_one_clock"), units("a_reset_in_the_middle", "both_threads_write_at_once", "a_program_reads_the_whole_verdict", "the_verdict_is_read_while_it_is_made")
RACE = units("what_counts_as_a_command", "what_a_new_slot_says_at_once", "every_role_has_its_own_edges", "the_last_edge_of_a_silent_lane", "the_learner_at_the_wrong_moment", "race_soak", "race_corners", "a_reset_in_the_middle_of_a_race", "how_close_bytes_may_come", "a_load_that_stops_in_the_middle", "a_rule_that_is_read_while_it_is_replaced", "how_long_a_lane_that_has_lost_waits",
             "a_frame_without_a_payload", "a_verdict_while_its_slot_is_read", "bits_too_many_at_the_ends_of_a_frame", "three_frames_behind_a_burst", "two_rules_and_one_frame")
TALKS = [("protocols", f"test_race_{t}", "1") for t in ("faults_1", "unknown_2", "hot_1")]
BRIDGE = units("bridge_corners", "bridge_between_two_programs", "bridge_soak", "thread_1_keeps_pace_with_thread_0", "how_far_thread_1_may_fall_behind", "words_of_a_program_in_front_of_a_race", "what_waits_for_the_win", "thread_1_stands_still_for_once") + [("protocols", f"test_bridge_{t}", "1") for t in ("1", "3", "hot_0")]
PINS = [*(("link", "test_host_link", str(i)) for i in range(1, 5)), ("top", "all", "0")]
TESTS = {
    "proto_thread.sv": CORE + HUNTER,          # the bits that it gives to the hunter
    "proto_learner.sv": LEARNER + SHARED,
    "crc_hunter.sv": HUNTER + SHARED,
    "rule_dict.sv": RACE + BRIDGE + TALKS + CORE,
    "proto_race.sv": RACE + BRIDGE + TALKS,
    "do_stream.sv": RACE + TALKS,
    "thread_bridge.sv": BRIDGE + RACE,         # it also has to keep out of a race without a bridge
    "proto_dpll.sv": DPLL + LEARNER + CORE,
    "proto_core.sv": CORE + RACE + BRIDGE + TALKS + SHARED + HUNTER + LEARNER + DPLL + PINS,
    "proto_fifo.sv": CORE + PINS,
    "proto_imem.sv": CORE + PINS,
    "proto_sync2.sv": CORE + PINS,
    "proto_rst_sync.sv": PINS,
    "proto_host_spi.sv": PINS,
    "tt_um_cop4047_proto_emu.v": PINS,
}

# (file, part of the text that --list prints, enough to mean exactly one change): why it makes no difference
NO_THREAD = "only seen in the first clock after a reset, when no thread runs and all levels are 0, so that there is no rising edge of SCK either"
SET_FIRST = "every command sets it before anything looks at it"
ZERO = "right after a reset this loads the status of thread 0, which is 0, as the register is"
EMPTY = "after a reset the FIFOs are empty, so that there is nothing to pop, and the first edge of SCK clears it"
COPY = "it copies the pins in every clock, also while nobody has begun to measure"
IDLE = "the learner is idle after a reset, which sets this to 0 in the next clock"
NO_HYPOTHESIS = "after a reset no hypothesis is left, and the command that brings them back sets the registers"
CLEARED = "its user holds it at 0 with `clr` after a reset: the thread is stopped, the learner is idle"
NO_RACE = "as long as no race is on, every clock sets it, and nobody looks at it"
MODULO = "the same number modulo its width"
EITHER = "a flag is set, or cleared, if either thread asks for it, so it does not matter which one did"
UNUSED = "the top level reads the run bits only to keep them from being reported as unused"
CHIP = "tt_um_cop4047_proto_emu"
STILL = "what a write puts on the output is seen by nobody on the chip: the thread stands still, and the host reads in another clock; the proof `imem` notices it"
GUARD = "a check of a parameter while the chip is built, no hardware: Icarus does not stop at it, the frontend of the proofs refuses both"
EMPTY_OBJECT = "outside of a race with a bridge every word can be seen at once, so `fresh` is 0: a_plain in formal/thread_bridge_props.sv"
STOPPED = "both threads are stopped after a reset, which clears it in the next clock"
SOLO = "`solo` is set together with `race_on` and goes with it"
EQUIVALENT = {
    ("proto_race.sv", "{score[l], miss[l], idle[l], drain[l]} <= ['0"): NO_RACE,
    ("proto_race.sv", "[{score[l], miss[l], idle[l], drain[l]} <= '0"): NO_RACE,
    ("proto_race.sv", "{begun[l], first[l]} <= ['0"): NO_RACE,
    ("proto_race.sv", "[{begun[l], first[l]} <= '0"): NO_RACE,
    ("proto_race.sv", "assign off = ([|we && -> ]"): "each of the two behind it asks for its own `we`",
    ("proto_race.sv", "assign out[l] = [on && -> ]"): "outside of a race `miss` and `idle` are 0, so no rules can fail",
    ("proto_race.sv", "!lead[l][&& !drain[l] -> ]"): "`drain` holds the thread and keeps `miss` and `idle` at 0",
    ("proto_race.sv", "wire win1 = [!solo && -> ]"): "with a bridge no report of thread 1 counts, so its score stays 0",
    ("proto_race.sv", "!off[&& ln_done -> ]"): "a verdict that is credible is done: a_credible in formal/learner_props.sv",
    ("proto_race.sv", "ln_ok[&& !locked -> ]"): "a win ends `learning` in the clock in which it sets `locked`",
    ("proto_race.sv", "(learning[&& !locked -> ]"): "a win ends `learning` in the clock in which it sets `locked`",
    ("proto_race.sv", "done <= ln_arm || install[|| locked -> ]"): "the win has cleared `done`, and as long as somebody leads `begun` is 0, so no lap ends",
    ("proto_race.sv", "n2 = cur[+ -> -]2'd2"): MODULO,
    ("proto_race.sv", "score[l][- -> +]AHEAD"): MODULO,
    ("proto_race.sv", "score[l] <= (score[l] [> -> >=] (sure ? 4'd11 : 4'd14)) ? 4'd15"): "11 + 4 and 14 + 1 are 15 as well",
    ("do_stream.sv", "errs[l], cut[l]} <= ['0 -> '1]; (1 of 2)"): NO_RACE,
    ("do_stream.sv", "errs[l], cut[l]} <= '0; -> ;] (1 of 2)"): NO_RACE,
    ("do_stream.sv", "[sh <= '1; -> ;] (1 of 2)"): NO_RACE,
    ("proto_imem.sv", "if (AW [!= -> ==] 6)"): GUARD,
    ("proto_imem.sv", "if ([AW != 6 -> !(AW != 6)])"): GUARD,
    ("proto_imem.sv", "port u_lo.A_REN [!we -> '1]"): STILL,
    ("proto_imem.sv", "port u_hi.A_REN [!we -> '1]"): STILL,
    ("thread_bridge.sv", "cut, hole} <= ['0 -> '1]; (1 of 2)"): STOPPED,
    ("thread_bridge.sv", "[{wp, cp, vp, rp, cut, hole} <= '0; -> ;] (1 of 2)"): STOPPED,
    ("thread_bridge.sv", "wire whole = [on && -> ]!off"): EMPTY_OBJECT,
    ("thread_bridge.sv", "wire only = [on && -> ]good"): EMPTY_OBJECT,
    ("thread_bridge.sv", "!whole[&& !cut -> ] && (fresh"): "a byte without room has set `hole` already, and it stays set as long as none finds room: a_broken in formal/thread_bridge_props.sv",
    ("thread_bridge.sv", "(bad[&& !lead -> ])"): "while the rules lead no good word waits, so there is nothing more to throw away: a_nothing_waits in formal/agree_props.sv",
    ("thread_bridge.sv", "!(good || bad[|| trip -> ]"): "behind a lost lead the thread is held until `clear`, which ends the object as well: r_drain, r_held, r_clear in formal/race_contract.sv",
    ("thread_bridge.sv", "good && ![cut -> hole] && (fresh > "): "with bytes that nobody has judged yet the two are the same: a_inside and a_broken in formal/thread_bridge_props.sv",
    ("thread_bridge.sv", "!whole && ![cut -> hole] && (fresh != '0)"): "with bytes that nobody has judged yet the two are the same: a_inside and a_broken in formal/thread_bridge_props.sv",
    ("thread_bridge.sv", "(hole && ![take -> add])"): "a byte that comes and finds no room is `miss`, which sets it in the same clock",
    ("do_stream.sv", "if ([!on || -> ]off)"): "a race ends with `off`, and no frame begins outside of one: r_on in formal/race_contract.sv",
    ("do_stream.sv", "(first[l] && ![begins -> keeps])"): "nobody wins while a frame of its own is on the line: a_whose in formal/stream_props.sv, r_apart in formal/race_contract.sv",
    ("thread_bridge.sv", "assign q = [valid -> taken] ?"): "only `sget bridge` looks at it, and takes the word in the same clock; the proof `bridge` notices it",
    ("thread_bridge.sv", "(bad && ![lead -> win])"): "no good word waits while the rules lead, so there is nothing more to drop: a_nothing_waits in formal/agree_props.sv; the proof `bridge` notices it, because it lets `lead` come without a win",
    ("thread_bridge.sv", "!(good || bad || [trip -> clear] || drop)"): "`drop` has `clear` in it, so this leaves `trip` out: see above",
    ("do_stream.sv", "want[l] <= [win[l] || -> ]"): "who wins has had a good object, which has set `want`: r_had in formal/race_contract.sv, a_before in formal/stream_props.sv",
    ("do_stream.sv", "want[l] <= [win -> works][l]"): "the same, for what has to set it is asked twice",
    ("do_stream.sv", "assign go = [on && -> ]"): "nobody leads and nobody drains outside of a race: r_idle in formal/race_contract.sv",
    ("proto_thread.sv", "is_fifo[&& ff_ready -> ]"): "a FIFO takes nothing when it is full and gives nothing when it is empty; the proof `handshake` notices it, because there the FIFO is not asked",
    ("proto_thread.sv", "lc_usb[&& (is_out || ev_in) -> ] && usb_bit"): "`hold` asks for `is_out` and the others for `usb_go`, which has the same condition",
    ("proto_thread.sv", "!a_rel[&& !a_val -> ]"): "where both say so, high wins: `(out_d & ~dr_lo) | dr_hi`",
    ("proto_thread.sv", "assign sig_re = [done && -> ]"): "`sget` waits for nothing, so this is a thread that is stopped, and then the bridge, which alone looks at it, is held empty; the proof `handshake` notices it",
    ("proto_thread.sv", "wire consume = [done && -> ]"): "who waits for a tick goes on as soon as there is one, so there is none to take or to lose while it waits",
    ("proto_learner.sv", "if (!rst_n) f <= ["): COPY,
    ("proto_learner.sv", "if (!rst_n) [f <="): COPY,
    ("proto_learner.sv", "u <= ['0"): IDLE,
    ("proto_learner.sv", "[u <= '0"): IDLE,
    ("proto_learner.sv", "e1 <= ['0 -> '1]; (1 of 3)"): IDLE,
    ("proto_learner.sv", "[e1 <= '0; -> ;] (1 of 3)"): IDLE,
    ("crc_hunter.sv", "zeros <= ['0 -> '1]; (1 of 2)"): NO_HYPOTHESIS,
    ("crc_hunter.sv", "[zeros <= '0; -> ;] (1 of 2)"): NO_HYPOTHESIS,
    ("crc_hunter.sv", "[ones <= '1; -> ;] (1 of 2)"): NO_HYPOTHESIS,
    ("proto_learner.sv", "synced[&& !restart -> ]"): "what it would count is cleared in the same clock: `restart` comes first wherever `counting` is used",
    ("proto_learner.sv", "if ([synced && -> ]full)"): "the counts are cleared before MEAS begins, and nothing is counted until `synced`, so no pin is full before",
    ("proto_learner.sv", "rarer = (part [< -> <=] whole - part)"): "the smaller of two equal numbers is either of them",
    ("proto_learner.sv", "if (rc [< -> <=] tm) tm <= rc;"): "it writes the value that is there",
    ("proto_learner.sv", "port u_unit.rst_n [rst_n -> '1]"): CLEARED,
    ("proto_core.sv", "port u_pll.rst_n [rst_n -> '1]"): CLEARED,
    (f"{CHIP}.v", "port u_core.run [run -> '0]"): UNUSED,
    (f"{CHIP}.v", "port u_core.run [run -> '1]"): UNUSED,
    ("proto_core.sv", ".en([go && -> ]!halted[t])"): "a thread that does not go has lost its n and d in the clock before, and a time base with d = 0 stands still",
    ("proto_core.sv", ".stop([!ln_arm && -> ]"): "the learner looks at `arm` first, in each of its registers",
    ("proto_core.sv", "([race_on && -> ]solo) ? by_role"): SOLO,
    ("proto_core.sv", ".on([race_on && -> ]solo)"): SOLO,
    ("proto_core.sv", ".flag_set(t_set[[t] -> [1-t]])"): EITHER,
    ("proto_core.sv", ".flag_clr(t_clr[[t] -> [1-t]])"): EITHER,
    ("proto_dpll.sv", "acc <= ['0 -> '1]; (1 of 2)"): CLEARED,
    ("proto_dpll.sv", "[acc <= '0; -> ;] (1 of 2)"): CLEARED,
    ("proto_dpll.sv", "tick <= [1'b0 -> 1'b1]; (1 of 2)"): CLEARED,
    ("proto_dpll.sv", "[tick <= 1'b0; -> ;] (1 of 2)"): CLEARED,
    ("proto_core.sv", "if (!rst_n) s3 <= ["): NO_THREAD,
    ("proto_core.sv", "if (!rst_n) [s3 <="): NO_THREAD,
    ("proto_fifo.sv", "if ([wr_en && -> ]!full) mem"): "the place behind the last word belongs to nobody, and the next write puts its own word there",
    ("proto_host_spi.sv", "[cmd <= C_STATUS"): SET_FIRST,
    ("proto_host_spi.sv", "h_prog_re = [in_data && -> ]"): "`have_addr` comes with a data byte and goes with CS#, as `in_data` does",
    ("proto_host_spi.sv", "cmd == C_WPROG[&& have_addr -> ]"): "`cnt` stays at 0 until the address is there",
    ("proto_host_spi.sv", "h_thr <= [1'b0"): SET_FIRST,
    ("proto_host_spi.sv", "[h_thr <= 1'b0"): SET_FIRST,
    ("proto_host_spi.sv", "h_addr <= ['0"): SET_FIRST,
    ("proto_host_spi.sv", "[h_addr <= '0"): SET_FIRST,
    ("proto_host_spi.sv", "load <= byte_done[&& !cs_n -> ]"): "with CS# high, and in the clock in which it falls, something else decides about `tx` and `armed`",
    ("proto_host_spi.sv", "load <= [1'b0"): ZERO,
    ("proto_host_spi.sv", "[load <= 1'b0"): ZERO,
    ("proto_host_spi.sv", "armed <= [1'b0 -> 1'b1]; (1 of 3)"): EMPTY,
    ("proto_host_spi.sv", "[armed <= 1'b0; -> ;] (1 of 3)"): EMPTY,
    ("proto_host_spi.sv", "tx <= {|rx_avail, [7'd0 -> 7'd1]}"): "the falling edge of CS# loads the status byte before any of these bits is shifted to the pin",
    ("proto_host_spi.sv", "{tx[6:0], [1'b0 -> 1'b1]}"): "it gets to the pin only behind the last bit of a byte, and the next answer is there two clocks later, before SCK can rise",
    ("proto_host_spi.sv", "in_data[&& cmd == C_RPROG -> ]"): "it also reads while the host writes: the thread stands still and nobody looks at the word",
    ("proto_host_spi.sv", "cmd == C_RPROG[&& have_addr -> ];"): "it also reads before the address has come, and once more at the right one before the first byte is due",
    ("proto_host_spi.sv", "cmd == C_RPROG [&& -> ||] have_addr"): "it also reads while the host writes: the thread stands still and nobody looks at the word",
}


def without(group):
    """The changes of members(): each register of this group left out, as --list prints it."""
    names = group.split(", ")
    for i, name in enumerate(names):
        yield "{" + (", ".join(names[:i] + [f"[{name}, -> ]"]) + ", ".join(names[i + 1:]) if i < len(names) - 1 else ", ".join(names[:i]) + f"[, {name} -> ]") + "} <= '0;"


# one register of a group that is not reset, for the reasons that hold for the whole group
EQUIVALENT.update({("thread_bridge.sv", part + " (1 of 2)"): STOPPED for part in without("wp, cp, vp, rp, cut, hole")})
EQUIVALENT.update({("do_stream.sv", part): NO_RACE for part in list(without("wp, cp, rp, ts[l]"))[:3]})
EQUIVALENT.update({("do_stream.sv", part + " (1 of 2)"): NO_RACE for part in without("want[l], first[l], lost[l], merged[l], errs[l], cut[l]")})
EQUIVALENT[("do_stream.sv", "{[busy, -> ]idx, left,")] = NO_RACE
EQUIVALENT[("proto_core.sv", "{hunt_on[, hunt_t -> ]} <= '0;")] = "hunt_on is 0 then, so the hunter takes no bit from either thread, and the two are only written together"
EQUIVALENT.update({("proto_race.sv", part): NO_RACE for part in (*without("score[l], miss[l], idle[l], drain[l]"), *without("begun[l], first[l]"),
                                                                 *list(without("on, solo, auto, locked, leader, learning, flip, done"))[1:])})      # all but `on` itself

# a signal replaced by its neighbour
FALLING = "only if SCK rises in the very clock in which CS# falls, and docs/HOST.md asks for five clocks between the two"
EVENT = "the two differ only in an event instruction, and this is never one"
ALU_ONLY = "`opb` is `rb` in every ALU instruction, and nobody else looks at it here"
EQUIVALENT.update({
    ("proto_host_spi.sv", "sck && ![cs_n -> cs_edge];"): FALLING,
    ("proto_host_spi.sv", "if ([cs_n -> cs_edge]) begin"): FALLING,
    ("proto_host_spi.sv", "cmd == C_WPROG && [have_addr -> in_data]"): "`cnt` stays at 0 until the address is there",
    ("proto_host_spi.sv", "h_prog_re = [in_data -> have_addr]"): "`have_addr` comes with a data byte and goes with CS#, as `in_data` does",
    ("proto_host_spi.sv", "h_prog_re = [in_data -> byte_done]"): "the word is looked at only in the clock behind `byte_done`, and its address has been there for a byte",
    ("proto_host_spi.sv", "cmd == C_RPROG && [have_addr -> in_data]"): "it also reads before the address has come, and once more at the right one before the first byte is due",
    ("proto_host_spi.sv", "load <= byte_done && ![cs_n -> cs_edge]"): "`byte_done` only comes behind a clock with CS# low, and then CS# is high now only if it has just risen",
    ("proto_learner.sv", "gap = ([un -> ticks]"): "the two differ only where one is 0 and the other 1",
    ("proto_learner.sv", "!one && ([un -> ticks]"): "the two differ only where one is 0 and the other 1, and then `one` decides",
    ("proto_learner.sv", "last = ([fits -> unit]"): "`unit` without `fits` is the next term",
    ("proto_learner.sv", "![restart -> refind]"): "what it would count is cleared in the same clock: `restart` comes first wherever `counting` is used, and `refind` only comes with `full`",
    ("proto_learner.sv", "restart || [refind -> found]"): "`found` is more only in FIND, where these registers still have the 0 from `arm`",
    ("proto_race.sv", "assign off = (|[we -> run]"): "each of the two behind it asks for its own `we`, and without a running thread the race is over anyway",
    ("proto_core.sv", ".en([go -> go_next]"): "a thread that does not go has lost its n and d in the clock before, and a time base with d = 0 stands still",
    ("proto_core.sv", "([race_on -> solo] && solo) ? by_role"): SOLO,
    ("proto_core.sv", ".on([race_on -> solo] && solo)"): SOLO,
    ("proto_core.sv", "(oe_d & [oe_we -> oe_d])"): "a thread sets a bit of `oe_d` only together with that of `oe_we`",
    ("proto_race.sv", "!off && [ln_done -> ln_ok]"): "a verdict that is credible is done: a_credible in formal/learner_props.sv",
    ("proto_race.sv", "ln_ok && ![locked -> win1]"): "a win ends `learning` in the clock in which it sets `locked`",
    ("proto_race.sv", "(learning && ![locked -> win1]"): "a win ends `learning` in the clock in which it sets `locked`",
    ("proto_race.sv", "install || [locked -> win1]"): "the win has cleared `done`, and as long as somebody leads `begun` is 0, so no lap ends",
    ("proto_thread.sv", "is_br && ![br_djnz -> ff_push]"): "the two differ only in branches that do not compare, and nobody looks at `opb` there",
    ("proto_thread.sv", "!a_rel && ![a_val -> a_rel]"): "where both say so, high wins: `(out_d & ~dr_lo) | dr_hi`",
    ("proto_thread.sv", "[wr_r -> rsel] == R_UO)"): EVENT,
    ("proto_thread.sv", "[wr_r -> rsel] == R_UIO)"): EVENT,
    ("proto_thread.sv", "br_take = in_lvl[[rsel -> wr_r]]"): EVENT,
    ("proto_thread.sv", "br_take = !in_lvl[[rsel -> wr_r]]"): EVENT,
    ("proto_thread.sv", "br_take = flags[[rsel -> wr_r]"): EVENT,
    ("proto_thread.sv", "br_take = !flags[[rsel -> wr_r]"): EVENT,
    ("proto_thread.sv", "[rsel -> wr_r][1] ? stufferr"): EVENT,
    ("proto_thread.sv", "[rsel -> wr_r][0] ? rxovf"): EVENT,
    ("proto_thread.sv", "(usb_go && ![is_out -> shift_tx]"): "the two differ only while `hold` is set, and with `phase` an `out` never holds",
    ("proto_thread.sv", "shr = (instr[25] ? ra : mirror(ra)) >> [rb -> opb]"): ALU_ONLY,
    ("proto_thread.sv", "3'd0: alu = [rb -> opb]"): ALU_ONLY,
    ("proto_thread.sv", "alu = ra | [rb -> opb]"): ALU_ONLY,
    ("proto_thread.sv", "alu = ra & [rb -> opb]"): ALU_ONLY,
    ("proto_thread.sv", "alu = ra ^ [rb -> opb]"): ALU_ONLY,
    ("proto_thread.sv", "is_fifo && [ff_ready -> met]"): "a FIFO takes nothing when it is full and gives nothing when it is empty",
    ("proto_thread.sv", "is_fifo && [ff_ready -> done]"): "a FIFO takes nothing when it is full and gives nothing when it is empty",
})


# a wire whose value comes a clock too late.  For those of the signal units the original and the changed unit were proven equal, register by register, with the contract of formal/race_contract.sv where the unit needs it; for the rule fields in proto_core.sv it is the proof `late`, formal/late_props.sv
COUNTS = "the counts stand still while the verdict is made, and for a clock before"
NEW_SLOT = "it changes only with the slot, and the ring of a lane with a new slot is empty, as is the bridge, so that no report counts in the first clock and no CRC comes off"
EQUIVALENT.update({
    ("proto_learner.sv", "was a clock later: "): "a level without glitches lasts two clocks or more, so behind an edge `now` is what it was a clock before",
    ("proto_learner.sv", "regular a clock later: "): COUNTS,
    ("proto_learner.sv", "wide a clock later: "): COUNTS,
    ("proto_learner.sv", "is_manch a clock later: "): COUNTS,
    ("proto_learner.sv", "is_usb a clock later: "): COUNTS,
    ("proto_race.sv", "proven[l] a clock later: "): "it changes only with the slot, which takes all points from the lane, and then the first term decides",
    ("proto_core.sv", "clocked[t] a clock later: "): NEW_SLOT,
    ("proto_core.sv", "has_crc[t] a clock later: "): NEW_SLOT,
    ("proto_core.sv", "crc_id[t] a clock later: "): NEW_SLOT,
    ("proto_core.sv", "do_id[t] a clock later: "): "it changes only with the slot, and when the line takes this byte of the header the slot has been the same for a clock or more",
    ("do_stream.sv", "head[l] a clock later: "): "nothing is pushed out of the lane that is on the line, and between two bytes of a frame there are ten bits",
    ("proto_host_spi.sv", "h_pop a clock later: "): "the byte that it takes was copied when the answer was loaded, and the next one is looked at a byte later; the proof `host` notices it",
    ("proto_core.sv", "h_prog_q a clock later: "): "as for `h_prog_re`: a thread that stands still has the same word at its output for the whole byte before the host link takes it",
    ("proto_host_spi.sv", "h_prog_re a clock later: "): "its address has been there for a byte before anybody looks at the word, so a clock does not matter",
})


def constant(m):
    width, base, digits = int(m[1]), m[2], m[3]
    if base == "b":
        return f"{width}'b{digits[:-1]}{1 - int(digits[-1])}"
    return f"{width}'d{(int(digits) + 1) % (1 << width)}"


def beside(m):
    """`[448 +: 16]` -> `[464 +: 16]`: the field beside it"""
    return f"[{int(m[1]) ^ int(m[2])} +: {m[2]}]"


OPERATORS = [                                  # pattern, replacement
    (r"&&", "||"), (r"\|\|", "&&"), (r"==", "!="), (r"!=", "=="),
    (r"(?<![\w)])!(?=[\w(])", ""), (r"~(?=[\w({])", ""),
    (r" \+ ", " - "), (r" - ", " + "), (r" & ", " | "), (r" \| ", " & "), (r" \^ ", " & "),
    (r" \? ", " && 1'b0 ? "), (r" \? ", " || 1'b1 ? "),
    (r"\b(\d+)'([bd])(\d+)\b", constant), (r"(?<![\w])'0", "'1"),
    (r"\b(\d+)'h([0-9A-Fa-f]+)\b", lambda m: f"{m[1]}'h{int(m[2], 16) ^ 1:0{len(m[2])}X}"),      # polynomials, sync bytes, the identity
    (r"(?<=\w)\[(\d+) \+: (\d+)\]", beside),
    (r"(?<=\w)\[(\d+)\](?![^=]*(?<![=!<])=(?!=))", lambda m: f"[{int(m[1]) ^ 1}]"),       # not on the left of an assignment
    (r"(?:\{[^{}]*\}|\b\w+(?:\[[^\]]*\])*) *<= [^;]*;", ";"),                              # a register keeps its value
]


def negated_ifs(line):
    """`if (c)` -> `if (!(c))`"""
    for m in re.finditer(r"\bif \(", line):
        depth, i = 1, m.end()
        while depth and i < len(line):
            depth += {"(": 1, ")": -1}.get(line[i], 0)
            i += 1
        if not depth:
            yield m.end(), i - 1, f"!({line[m.end():i - 1]})"


def boundaries(line):
    """`>=` -> `>` and so on: the value just at the limit goes to the other side.  A limit that is no constant, as in `fresh > crc_len`, is reached by nothing else in here."""
    if re.search(r"\bfor \(", line):
        return
    for m in re.finditer(r"(?<= )(>=|<=|>|<)(?= )", line):
        if m[1] == "<=" and line[:m.start()].count("(") == line[:m.start()].count(")"):
            continue                           # an assignment
        yield m.start(), m.end(), m[1][:-1] if len(m[1]) == 2 else m[1] + "="


def side(line, i, step):
    """From the operator at `i`, how far its operand goes to the left (-1) or to the right (1): up to the next operator that binds no tighter than `||`, or to the bracket around both."""
    depth, opens = 0, "([{" if step > 0 else ")]}"
    while 0 <= i < len(line):
        c = line[i]
        if c in "()[]{}":
            depth += 1 if c in opens else -1
            if depth < 0:
                break
        elif not depth and (c in "?,;" or line[i:i + 2] in ("&&", "||") or line[i - 1:i + 1] in ("&&", "||")):
            break
        elif not depth and c in ":=" and line[max(i - 1, 0):i + 2].strip(" ") in (":", "="):
            break                              # of a condition or an assignment, not `==`, `!=`, `<=`
        elif not depth and line[i - 1:i + 1] == "<=" and line[:i].count("(") == line[:i].count(")"):
            break                              # the other assignment
        i += step
    return i if step > 0 else i + 1


def operands(line):
    """`a && b` -> `a`, and -> `b`: a condition is left out.  With `||` instead of `&&` the change is so loud that the tests notice it somewhere else."""
    found = set()
    for m in re.finditer(r" (&&|\|\|) ", line):
        a, b = side(line, m.start() - 1, -1), side(line, m.end(), 1)
        a += len(line[a:m.start()]) - len(line[a:m.start()].lstrip())
        b -= len(line[m.end():b]) - len(line[m.end():b].rstrip())
        for left, right in ((a, m.end()), (m.start(), b)):       # the left one with the operator, or the right one
            if (text := line[:left] + line[right:]) not in found:
                found.add(text)
                yield left, right, ""


def members(line):
    """`{a, b, c} <= '0;` -> `{a, c} <= '0;`: one register of a group keeps its value.  If the whole assignment is missing, the loudest register is noticed, and that says nothing of the others."""
    m = re.search(r"\{([^{}]*,[^{}]*)\} <= '0;", line)
    names = list(re.finditer(r"[^,\s][^,]*(, *)?", m[1])) if m else []
    for i, name in enumerate(names):
        a, b = m.start(1) + name.start(), m.start(1) + name.end()
        if i == len(names) - 1:                # with the comma in front of it
            a -= len(names[i - 1][1])
        yield a, b, ""


def relatives(lines):
    """{name: [(other, first line where it can be used, last one)]} for the signals of a module, its neighbours first: the next and the one before among those of the same width and shape
    that are the same kind of thing (an input, or a signal inside).  One that is calculated from others counts only behind its line: in front of it there could be a loop."""
    kinds, debug, inside = {}, False, (-1, len(lines))
    for n, line in enumerate(lines):
        if re.match(r"    for \(genvar", line):     # what is declared in there is unknown outside
            inside = n, next(i for i in range(n, len(lines)) if re.match(r"    end\b", lines[i]))
        elif n > inside[1]:
            inside = -1, len(lines)
        debug = (debug or line.startswith("`ifndef SYNTHESIS")) and not line.startswith("`endif")
        if debug:
            continue
        m = re.match(r"\s*(input +wire|wire|logic)\s+((?:\[[^\]]*\]\s*)*)(.*)", line.split("//")[0])
        if not m:
            continue
        text, names = m[3], []
        if "=" in text:                        # `wire a = ...;`: one name
            names = re.findall(r"^(\w+)\s*=", text)
        elif "[" not in text:                  # not a memory
            names = re.findall(r"\w+", text)
        group = kinds.setdefault((m[1].split()[0] == "input", re.sub(r"\s", "", m[2])), [])
        group += [(name, n if "=" in text else inside[0], inside[1]) for name in names if name not in ("clk", "rst_n", "_unused")]
    return {g[i][0]: list(dict.fromkeys((g[(i + 1) % len(g)], g[i - 1]))) for g in kinds.values() if len(g) > 1 for i in range(len(g))}


def wrong_names(n, line, others):
    """A signal is taken for another one of the same width: `cp` for `wp`, `bad` for `good`.  Only where it is read, and only the two neighbours from relatives()."""
    left = re.match(r"\s*(?:(?:input|output|wire|logic)\b[^=]*=(?!=)|(?:assign |if \([^=]*\) |else )*[^=(]*?<?=(?!=))", line)
    if re.match(r"\s*(input|output|logic)\b", line):
        return
    for m in re.finditer(r"(?<![\w.'`])[a-zA-Z_]\w*\b(?!\s*\()", line):
        if left and m.start() < left.end():
            continue
        for other, first, last in others.get(m[0], ()):
            if first < n < last:
                yield m.start(), m.end(), other


def exchanged(line):
    """`{a, b}` -> `{b, a}`: two neighbours in a concatenation that is read.  Equal ones are left alone."""
    for m in re.finditer(r"\{([^{}]*,[^{}]*)\}", line):
        if re.match(r"\s*<?=(?!=)", line[m.end():]):
            continue                           # it is written
        parts, depth, start = [], 0, m.start(1)
        for i in range(m.start(1), m.end(1) + 1):
            c = line[i]
            depth += {"(": 1, "[": 1, ")": -1, "]": -1}.get(c, 0)
            if not depth and (c == "," or i == m.end(1)):
                parts.append((start, i))
                start = i + 1
        for (a, b), (c, d) in zip(parts, parts[1:]):
            one, two = line[a:b].strip(), line[c:d].strip()
            if one != two:
                yield a, d, f"{two}, {one}"


def late(line):
    """`wire a = b && c;` -> a register with this value: everybody who reads it is a clock too late.  Nothing above changes *when* a signal is there.  (what --list prints, the changed line)"""
    m = re.match(r"(\s*)(?:wire\s+((?:\[[^\]]*\]\s*)*)(\w+)|assign\s+(\w+(?:\[\w+\])?))\s*=(?!=)\s*([^;]+);\s*$", line)
    if m:
        indent, dims, wire, out, value = m.groups()
        declared = f"logic {dims}{wire} = '0; " if wire else ""
        yield f"{wire or out} a clock later: {line}", f"{indent}{declared}always_ff @(posedge clk) {wire or out} <= {value};"


def ports(module):
    """{name: input or output} of a module of src/"""
    for name in sorted(os.listdir(SRC)):
        if not name.endswith((".sv", ".v")):
            continue
        with open(os.path.join(SRC, name), encoding="utf-8") as f:
            text = re.sub(r"//.*", "", f.read())
        m = re.search(rf"\bmodule {module}\b(.*?)\n\);", text, re.S)
        if m:
            return {p: way for way, p in re.findall(r"\b(input|output)\b[^,\n]*?(\w+)[ ]*(?=,|\n|$)", m[1])}
    raise ValueError(f"no module {module}")


def closing(text, i):
    """The place behind the bracket that closes the one at `i`."""
    depth = 0
    while True:
        depth += {"(": 1, ")": -1}.get(text[i], 0)
        i += 1
        if not depth:
            return i


def connections_of(file):
    """The wires between the modules, which no operator is part of: every port of every instance is tied to 0 and to 1, one at a time.  Of an output, the wire is tied that it drives."""
    with open(os.path.join(SRC, file), encoding="utf-8") as f:
        text = f.read()
    code = re.sub(r"//[^\n]*", lambda m: " " * len(m[0]), text)
    for m in re.finditer(r"^ +(proto_\w+|crc_hunter|rule_dict|do_stream|thread_bridge|RM_\w+) (?=#\(|u_)", code, re.M):
        start = m.end()
        if code[start] == "#":
            start = closing(code, start + 1)
        inst = re.compile(r"\s*(u_\w+)\s*(?=\()").match(code, start)
        end, way, seen = closing(code, inst.end()), ports(m[1]), set()
        for c in re.finditer(r"\.(\w+)", code[inst.end():end]):
            a, b, name = inst.end() + c.start(), inst.end() + c.end(), c[1]
            wire = name
            if code[b] == "(":
                wire, b = code[b + 1:closing(code, b) - 1], closing(code, b)
            if name not in way:
                raise ValueError(f"{file}: {name} is no port of {m[1]}")
            seen.add(name)
            if name in ("clk", "A_CLK"):
                continue                       # without a clock there is no circuit
            for value in ("'0", "'1"):
                if re.fullmatch(rf"\d*'[bd]?{value[1]}", wire):
                    continue                   # it is that already
                tied, head = (f".{name}({value})", "") if way[name] == "input" else (f".{name}()", f" assign {wire} = {value};")
                yield text.count("\n", 0, a) + 1, f"port {inst[1]}.{name} [{wire} -> {value}]", text[:m.start()] + head + text[m.start():a] + tied + text[b:]
        if seen != set(way):                   # nothing is left out in silence
            raise ValueError(f"{file}: {inst[1]} leaves {sorted(set(way) - seen)} open")


def lanes_of(line, var):
    """`[t]` -> `[1-t]`: what belongs to the other thread, or to the other lane.  Not on the left of an assignment, where both would drive the same."""
    left = re.match(r"\s*(?:assign |if \([^=]*\) |else )*[^=(]*?(?=<?=(?!=))", line)
    for m in re.finditer(rf"(?<=\w)\[{var}\]", line):
        if not left or m.start() >= left.end():
            yield m.start(), m.end(), f"[1-{var}]"


def mutants(file):
    """(line number, text for people, the whole changed file).  Lines that occur more than once get a number: "(2 of 3)"."""
    found = [*changes_of(file), *connections_of(file)]
    total, so_far = Counter(what for _, what, _ in found), Counter()
    for n, what, text in found:
        so_far[what] += 1
        yield n, what + (f" ({so_far[what]} of {total[what]})" if total[what] > 1 else ""), text


def changes_of(file):
    with open(os.path.join(SRC, file), encoding="utf-8") as f:
        lines = f.read().split("\n")
    inside = False                             # the body of the module
    debug, lane, others = False, None, relatives(lines)
    for n, full in enumerate(lines):
        line = re.sub(r"/\*.*?\*/", lambda m: " " * len(m[0]), full).split("//")[0].rstrip()
        debug = (debug or line.startswith("`ifndef SYNTHESIS")) and not line.startswith("`endif")
        if not inside or debug or line.startswith("`") or re.match(r"\s*wire _unused", line):
            inside = inside or line == ");"
            continue
        two = re.search(r"\bfor \(genvar (\w) = 0; \1 < 2;", line)
        lane = two[1] if two else lane
        if re.match(r"    end\b", line):       # the end of the block with one half for each of the two
            lane = None
        changes = [(m.start(), m.end(), new(m) if callable(new) else new) for old, new in OPERATORS for m in re.finditer(old, line)]
        for a, b, new in changes + list(negated_ifs(line)) + list(boundaries(line)) + list(members(line)) + list(operands(line)) + list(wrong_names(n, line, others)) + list(exchanged(line)) + (list(lanes_of(line, lane)) if lane else []):
            text = f"{line[:a]}[{line[a:b].strip()} -> {new.strip()}]{line[b:]}".strip()
            yield n + 1, re.sub(r"\s+", " ", text), "\n".join(lines[:n] + [line[:a] + new + line[b:]] + lines[n + 1:])
        for what, new in late(line):
            yield n + 1, re.sub(r"\s+", " ", what), "\n".join(lines[:n] + [new] + lines[n + 1:])


# for -k: the kinds of changes that have no common text
KINDS = {"left-out": r"\[(&&|\|\|) .* -> \]|\[.* (&&|\|\|) -> \]", "names": r"\[[a-zA-Z_]\w* -> [a-zA-Z_]\w*\]", "exchanged": r"\[\s*(.+), (.+) -> \2, \1\]", "late": r"^\S+ a clock later: "}


def wanted(text, what):
    """-k: a part of what --list prints, or one of KINDS"""
    return bool(re.search(KINDS[text], what)) if text in KINDS else text in what


def run(file, text):
    """(verdict, what noticed it)"""
    with tempfile.TemporaryDirectory(prefix="mutant_") as d:
        src = os.path.join(d, "src")
        shutil.copytree(SRC, src)
        with open(os.path.join(src, file), "w", encoding="utf-8") as f:
            f.write(text)
        for test in TESTS[file]:
            try:
                r = subprocess.run([sys.executable, "run.py", *test], cwd=TB, env=dict(os.environ, RTL_DIR=src), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,      # stdin: at a $stop vvp would wait for a command
                                   stderr=subprocess.STDOUT, text=True, errors="replace", timeout=TIMEOUT_S)
            except subprocess.TimeoutExpired:
                return "undecided", f"{' '.join(test)}: no result in {TIMEOUT_S} s"
            if re.search(r"passed, FAILED: \[", r.stdout):
                return "noticed", " ".join(test)
            if r.returncode:
                return ("undecided" if "results.xml" in r.stdout else "not compiled"), " ".join(re.findall(r".*error.*", r.stdout)[:2])[:200]
    return "missed", ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-k", default="", help="only changes with this text, or of this kind: " + ", ".join(KINDS))
    ap.add_argument("-f", choices=TESTS, action="append", help="only this file")
    ap.add_argument("-j", type=int, default=max(os.cpu_count() // 3, 1))
    ap.add_argument("--sample", type=int, help="only so many, drawn at random")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    every = [(f, *m) for f in TESTS for m in mutants(f)]
    known = set()
    for file, part in EQUIVALENT:
        mine = [j[:3] for j in every if j[0] == file and part in j[2]]
        hits = [j for j in mine if j[2] == part] or mine               # a whole line can be a part of another one
        if len(hits) != 1:                     # one reason excuses one change
            sys.exit(f"EQUIVALENT: {part!r} is in {len(hits)} changes of {file}")
        known.update(hits)
    jobs = [j for j in every if wanted(a.k, j[2]) and j[0] in (a.f or TESTS)]
    if a.sample:
        jobs = random.Random(0).sample(jobs, min(a.sample, len(jobs)))
    if a.list:
        for f, n, what, _ in jobs:
            print(f"{f}:{n}: {what}")
        return 0

    count, by_test, bad = Counter(), Counter(), 0
    with ThreadPoolExecutor(a.j) as pool:
        # the control: without a change every test has to pass, or a failing one proves nothing
        control = {pool.submit(run, f, open(os.path.join(SRC, f), encoding="utf-8").read()): f for f in {min(f for f in TESTS if TESTS[f] == TESTS[j[0]]) for j in jobs}}
        todo = {pool.submit(run, f, text): (f, n, what) for f, n, what, text in jobs}
        for done in as_completed([*control, *todo]):
            verdict, detail = done.result()
            if done in control:
                if verdict != "missed":
                    print(f"INVALID: the tests fail without any change: {detail}", flush=True)
                    pool.shutdown(cancel_futures=True)
                    return 2
                print(f"control: the design as it is passes the tests of {control[done]}", flush=True)
                continue
            job = todo[done]
            if verdict == "missed" and job in known:
                verdict = "no difference"
            elif verdict == "noticed" and job in known:
                verdict = "noticed, but listed as equivalent"
            count[verdict] += 1
            by_test[detail] += verdict == "noticed"
            if verdict not in ("noticed", "no difference"):
                bad += verdict != "not compiled"
                print(f"{verdict.upper()} {job[0]}:{job[1]}: {job[2]}  {detail if verdict != 'missed' else ''}", flush=True)
    print(f"{len(jobs)} changes: " + ", ".join(f"{n} {v}" for v, n in count.most_common()))
    print("noticed by: " + ", ".join(f"{t} {n}" for t, n in by_test.most_common() if n))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
