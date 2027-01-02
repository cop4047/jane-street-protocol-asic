// do_stream: a host that puts the payloads of the frames together, one behind the other, knows where something is missing.
//
// stream_props.sv keeps one debt for each lane: a byte was lost, and the next frame has to say so.  This follows the hole itself, any one, chosen by the solver: a byte that was pushed out, or that found no room.  So many
// bytes of its lane are still in front of it.  Before the first byte from behind the hole goes on the line, a frame has had bit 3: the frame with this byte or an earlier one, and never one that was fixed before the loss.
// So as long as no frame has bit 3, what the host has is without a hole, and it does not have to wait for a later frame to be sure of the bytes that it has got.  A lane that has lost the lead ends with no hole untold.
//
// And a frame without a payload has a reason: it is the last one of its lane, or bytes were lost.  One that says that it has more than one object has two bytes or more, or bytes were lost.  So a host that gets any other
// one knows that the line has damaged it, although its CRC fits.
//
// What a bad report takes back is no hole in this sense, nor is a CRC: no good byte is missing then.  And if the race ends, everything ends.
`default_nettype none
`include "sva.svh"

module told_props (
    input wire             clk, rst_n, src, pop,
    input wire [1:0]       shed, miss, works, good, bad, trip, drained, comes,
    input wire [4:0]       left,
    // stream_props.sv
    input wire             live, fixes, closed,
    input wire [1:0]       wipe, gone, owes,
    input wire [1:0][4:0]  held, valid, kept,
    input wire [1:0][1:0]  objects,
    input wire [7:0]       marks
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic       pick, pick_l, hole, who, told;
    any_value u_pick (.Y(pick));
    any_value u_lane (.Y(pick_l));
    logic [4:0] place;                       // so many bytes of its lane are in front of it
    wire        here  = hole ? who : pick_l;
    wire  [4:0] after = works[here] ? kept[here] - 5'(gone[here]) : (good[here] || bad[here] || trip[here]) ? kept[here] : held[here] + 5'(comes[here]) - 5'(gone[here]);      // bytes behind this clock
    wire        opens = live && !wipe[here] && (shed[here] || miss[here]);
    wire  [4:0] front = place - 5'(gone[here] && place != 5'd0);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {hole, who, told, place} <= '0;
        else if (!hole) begin
            if (pick && opens) {hole, who, told, place} <= {1'b1, pick_l, 1'b0, shed[pick_l] ? 5'd0 : after};       // the oldest byte, or the youngest one
        end else if (wipe[who] || (pop && src == who && place == 5'd0)) hole <= 1'b0;       // the first byte from behind it is on the line: t_in_time
        else begin
            place <= front > after ? after : front;                                         // what was in front of it can be taken back
            told  <= told || (fixes && src == who);
        end

    `IF_THEN(t_in_time, live && hole && pop && src == who && place == 5'd0, told)
    `IF_THEN(t_bit_3, live && hole && !told && fixes && src == who, marks[3])              // the first frame that is fixed behind the loss says so
    `IF_THEN(t_at_the_end, live && hole && drained[who], told)
    `IF_THEN(t_empty, live && fixes && valid[src] == 5'd0, marks[1] || marks[3])
    `IF_THEN(t_merged, live && fixes && marks[4], valid[src] >= 5'd2 || marks[3])
    for (genvar l = 0; l < 2; l++) begin : g                         // why: each object that is not told yet has a byte in the ring, behind those of the frame on the line
        `IF_THEN(t_worth, live && !owes[l], valid[l] >= (closed && src == 1'(l) ? left : 5'd0) + 5'(objects[l]))
    end
    // what makes it inductive
    `IF_THEN(t_place, hole, place <= held[who])
    `IF_THEN(t_debt, hole && !told, owes[who])
    `IF_THEN(t_behind, live && hole && !told && closed && src == who, left <= place)       // the frame on the line was fixed before the loss, and has nothing from behind it

`ifdef WITNESS
    c_pushed_out: cover property (@(posedge clk) started && ok && live && hole && !told && place == 5'd0 && fixes && src == who);
    c_refused: cover property (@(posedge clk) started && ok && live && hole && !told && place >= 5'd10 && closed && src == who);
    c_last_empty: cover property (@(posedge clk) started && ok && live && closed && trip[src] && valid[src] == left && objects[src] == 2'd0 && !owes[src]);      // the frame on the line takes all that there is, and the lane loses the lead: the next one is its last, and empty
    c_all_lost: cover property (@(posedge clk) started && ok && live && fixes && valid[src] == 5'd0 && !marks[1]);
    c_in_time: cover property (@(posedge clk) started && ok && live && hole && told && pop && src == who && place == 5'd0);
`endif
endmodule

bind do_stream told_props u_told (.clk, .rst_n, .src, .pop, .works, .good, .bad, .trip, .drained, .left,
    .shed({g_ring[1].shed, g_ring[0].shed}), .miss({g_ring[1].miss, g_ring[0].miss}), .comes(u_stream_props.comes),
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .closed(u_stream_props.closed), .wipe(u_stream_props.wipe), .gone(u_stream_props.gone), .owes(u_stream_props.owes),
    .held(u_stream_props.held), .valid(u_stream_props.valid), .objects(u_stream_props.objects), .kept({u_stream_props.g_lane[1].kept, u_stream_props.g_lane[0].kept}), .marks(u_stream_props.marks));

`default_nettype wire
