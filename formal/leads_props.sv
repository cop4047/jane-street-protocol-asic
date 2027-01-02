// do_stream: the frames of two leads never mix.  docs/ISA.md, section 7: FLAGS 0 "the first frame since this slot has won", 1 "the last one: the slot has lost the lead".
//
// Two lanes share one line, and one can win while the other one still has bytes to send.  A host wants to open something when a slot takes the lead and to close it when it loses it.  This says that it can, from the frames alone: behind
// a frame with bit 0 come the others of this lead, with the same lane, SLOT, DO_ID and mode and without bit 0, up to the one with bit 1.  Behind that one the next frame has bit 0 again.  Both bits are in one frame if a lead has only one.
// What the host keeps is taken from its last frame and from nothing else, so one that begins to listen in the middle of a race is right from the second frame on.  A bit 0 where none belongs says that the race has ended in between, or that
// a frame was damaged on its way.
//
// `seen_*` is this host.  It knows DO_ID from the byte that was on the line, and the others from the frame whose contents are fixed.
`default_nettype none
`include "sva.svh"

module leads_props (
    input wire             clk, rst_n, src, busy, leader, load,
    input wire [1:0]       win, lead, drain, drained,
    input wire [1:0][2:0]  slot,
    input wire [1:0][7:0]  do_id,
    input wire [1:0][1:0]  mode,
    input wire [7:0]       data,
    // stream_props.sv
    input wire             live, fixes, closed,
    input wire [1:0]       won,
    input wire [4:0]       count,
    input wire [7:0]       marks, marks_then
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic       seen_open, seen_lane;        // the last frame was not the last one of its lead
    logic [2:0] seen_slot;
    logic [7:0] seen_id, id_now;             // DO_ID of the last frame, and of the one on the line
    logic [1:0] seen_mode;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     {seen_open, seen_lane, seen_slot, seen_id, id_now, seen_mode} <= '0;
        else if (!live) seen_open <= 1'b0;
        else begin
            if (load && count == 5'd2) id_now <= data;
            if (fixes) {seen_open, seen_lane, seen_slot, seen_id, seen_mode} <= {!marks[1], marks[2], data[2:0], id_now, marks[7:6]};
        end

    `IF_THEN(l_first, live && fixes && !seen_open, marks[0])
    `IF_THEN(l_same, live && fixes && seen_open, !marks[0] && marks[2] == seen_lane && data[2:0] == seen_slot && id_now == seen_id && marks[7:6] == seen_mode)
    for (genvar l = 0; l < 2; l++) begin : g
        `IF_THEN(l_every, live && win[l], !won[l])                                             // no win is swallowed: the one before it has had its first frame
        `IF_THEN(l_whole, live && drained[l], !won[l] && !seen_open)                           // and no lead is over before its first and its last frame

        // what makes it inductive: the lane that the host has open is the one that has had its first frame, and not yet its last one
        wire open_ = (lead[l] || drain[l]) && !won[l] && !(closed && src == 1'(l) && marks_then[1]);
        `IF_THEN(l_open, live && open_, seen_open && seen_lane == 1'(l) && seen_slot == slot[l] && seen_id == do_id[l] && seen_mode == mode[l])
        `IF_THEN(l_shut, live && seen_open && seen_lane == 1'(l), open_)
        `IF_THEN(l_later, live && open_ && (lead[!l] || drain[!l]), drain[l] && leader != 1'(l))       // whoever else has won did so behind it, and waits
    end
    `IF_THEN(l_last, live && closed, seen_open == !marks_then[1] && (!marks_then[1] || !won[src]))
    `IF_THEN(l_order, live && busy && drain[!leader], src == !leader)                           // as o_first in order_props.sv
    `IF_THEN(l_id, live && busy && count == 5'd3, id_now == do_id[src])

`ifdef WITNESS
    c_handed_over: cover property (@(posedge clk) started && ok && live && fixes && !seen_open && marks[0] && seen_lane != src);       // a lead of the other lane begins
    c_goes_on: cover property (@(posedge clk) started && ok && live && fixes && seen_open && !marks[1]);
    c_waits: cover property (@(posedge clk) started && ok && live && fixes && seen_open && marks[1] && lead[!src] && won[!src]);       // the next one has won already
`endif
endmodule

bind do_stream leads_props u_leads (.clk, .rst_n, .src, .busy, .leader, .load, .win, .lead, .drain, .drained, .slot, .do_id, .mode, .data,
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .closed(u_stream_props.closed), .won(u_stream_props.won), .count(u_stream_props.count),
    .marks(u_stream_props.marks), .marks_then(u_stream_props.marks_then));

`default_nettype wire
