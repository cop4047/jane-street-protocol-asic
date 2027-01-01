// do_stream: the times in the frames never go back, from docs/ISA.md, section 7: "TS counts microseconds at 60 MHz, modulo 2^16".
//
// toolchain/do_parser.py adds (TS - last TS) modulo 2^16 to its clock.  So a frame that is one microsecond older than the one in front of it would put the clock of the host 65 ms ahead, for good.  Two lanes
// fill the frames, each with times of its own, and a frame is sent long after its time was taken, so that the order holds is not plain to see.
//
// A solver cannot count the time without end.  Instead there is ONE moment, any, which the solver chooses, and each time that is kept has a bit: was it taken behind this moment?  If a frame from behind the moment
// were followed by one from before it, for any moment, the times would go back.  Because the moment is free, this is the order of all frames, to the clock and not only to the microsecond, also of two races.
// What the host adds: no more than 65 ms between two frames, or it cannot know how often the 16 bits have overflowed.
`default_nettype none
`include "sva.svh"

module order_props (
    input wire             clk, rst_n, on, leader, src, busy,
    input wire [1:0]       works, win, trip, lead, drain, want,
    // stream_props.sv, which says that the TS of a frame is one of these three times of its lane: a_frame, a_stamp
    input wire             live, fixes,
    input wire [1:0]       wipe, won,
    input wire [1:0][1:0]  objects
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic pick, late;                        // the moment is over
    any_value u_pick (.Y(pick));
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) late <= 1'b0;
        else        late <= late || pick;

    logic [1:0] l_won, l_lost, l_object;     // these times are from behind it.  They are taken in the clocks in which stream_props.sv takes t_won, t_lost and t_object
    logic       l_frame;                     // and so was that of the youngest frame whose TS is fixed
    for (genvar l = 0; l < 2; l++) begin : g
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) {l_won[l], l_lost[l], l_object[l]} <= '0;
            else if (!wipe[l]) begin
                if (win[l])  l_won[l]  <= late;
                if (trip[l]) l_lost[l] <= late;
                if (works[l] && ((fixes && src == 1'(l)) || objects[l] == 2'd0)) l_object[l] <= late;
            end
    end
    wire [1:0] l_ts = {drain[1] ? l_lost[1] : won[1] ? l_won[1] : l_object[1], drain[0] ? l_lost[0] : won[0] ? l_won[0] : l_object[0]};
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     l_frame <= 1'b0;
        else if (fixes) l_frame <= l_ts[src];

    `IF_THEN(a_never_back, fixes && l_frame, l_ts[src])

    // what makes it inductive
    wire [1:0] says = (lead & want) | drain;                         // these lanes will send the time that they have now
    `ALWAYS(o_past, late || {l_won, l_lost, l_object, l_frame} == '0)
    for (genvar l = 0; l < 2; l++) begin : g_says
        `IF_THEN(o_next, on && says[l] && l_frame, l_ts[l])
    end
    `IF_THEN(o_older, on && drain[!leader] && says[leader] && l_ts[!leader], l_ts[leader])       // who has lost before the other one has won is the older one
    `IF_THEN(o_first, on && busy && drain[!leader], src == !leader)                              // and is sent first

    `REACH(c_moment, fixes && l_ts[src] && !l_frame && $past(late, 3))
`ifdef WITNESS
    `REACH(c_two_lanes, live && drain[0] && lead[1] && says[1] && l_ts[1] && !l_ts[0])           // the moment lies between the times of two lanes that wait for the line
`endif
endmodule

bind do_stream order_props u_order (.clk, .rst_n, .on, .leader, .src, .busy, .works, .win, .trip, .lead, .drain, .want,
    .live(u_stream_props.live), .fixes(u_stream_props.fixes), .wipe(u_stream_props.wipe), .won(u_stream_props.won), .objects(u_stream_props.objects));

`default_nettype wire
