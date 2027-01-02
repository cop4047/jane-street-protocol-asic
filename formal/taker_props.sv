// thread_bridge from its far end: a thread 1 that knows nothing but docs/ISA.md, section 8, takes words with `sget bridge` whenever it likes, and begins a new object behind each word with bit 8.
//
// thread_bridge_props.sv says what happens to a word inside.  This says what that is good for: byte number n of an object that thread 0 has received is byte number n of an object that thread 1 collects, bit 8 comes
// with the last byte in front of the CRC and with no other, and bit 14 only with the first one.  So each object that arrives has its length and its bytes, nothing of two objects is mixed, and not one byte of a CRC is seen.
// Which ones arrive, and that a missing one is told, is in thread_bridge_props.sv.
// examples/bridge.s counts on it: it sends a frame for everything between two bits 8.
//
// Words of `sput bridge` may be in the bridge as well, in front of a race and behind it: they have the bit 8 that a program gives them.  If the last one in front of a race has it, all of this is true of the objects of the race.  If a
// program forgets it, the first object that crosses has a wrong beginning (c_loose), because thread 1 takes it for the rest of the program's.  That is all: the object behind it is right again (c_again), without a stop.
`default_nettype none
`include "sva.svh"

module taker_props (
    input wire        clk, rst_n, clr, we, on, re, lead, win,
    input wire [8:0]  wd,
    input wire [1:0]  crc_len,
    input wire [15:0] q,
    // the inside
    input wire [4:0]  cp, vp, rp,
    input wire [15:0] last,
    // the word that thread_bridge_props.sv follows, and its counts
    input wire        pick, follow, raced, final_, mark, proven, crosses, room, fails, judged, gone,
    input wire [7:0]  val,
    input wire [4:0]  ahead, held, fine, seen, fine_n,
    input wire [5:0]  came
);
    logic started = 1'b0;
    always_ff @(posedge clk) started <= 1'b1;
    wire ok = rst_n;

    logic written;                           // a program has written words since the bridge was emptied
    logic loose, loose_v;                    // the last word in front of what nobody has judged yet was not the end of an object; the same for the last word that thread 1 can see, or has had
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)   {written, loose, loose_v} <= '0;
        else if (clr) {written, loose, loose_v} <= '0;
        else begin
            written <= written || (we && !on);
            if (!on) begin
                if (room) {loose, loose_v} <= {2{!wd[8]}};
            end else if (fails) loose <= loose_v;                    // what was found good is taken back as well, and the next object is behind the program's word again
            else begin
                if (crosses)     loose   <= 1'b0;
                if (lead || win) loose_v <= loose && !crosses;
            end
        end

    // ------------------------------------------------------------------ thread 1: what it knows is `re` and q
    logic [4:0] n;                           // bytes of this object that it has; it stops at 31
    wire        takes = re && q[15];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     n <= '0;
        else if (clr)   n <= '0;
        else if (takes) n <= q[8] ? 5'd0 : n + 5'(n != 5'd31);

    // ------------------------------------------------------------------ thread 0: the word that is followed was byte number `nth` of its object, which had `size` bytes without its CRC
    logic [5:0] nth, size;
    logic       fair;                        // and nothing was in front of it that has no end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {nth, size, fair} <= '0;
        else if (!follow) begin
            if (pick && room) {nth, fair} <= {came, !loose};
        end else if (crosses && !proven) size <= came - 6'(crc_len);

    wire now = fair && follow && raced && gone && ahead == 5'd0;
    `IF_THEN(a_takes, now, takes && q[7:0] == val)
    `IF_THEN(a_nth, now, {1'b0, n} == nth)                           // the same place in the object
    `IF_THEN(a_size, now, nth < size && q[8] == (nth + 6'd1 == size))         // the last byte in front of the CRC ends it, and no other
    `IF_THEN(a_warned, now && q[14], n == 5'd0)                      // "something is missing" is said in front of an object and never inside

    // ------------------------------------------------------------------ what makes it inductive
    wire [4:0] at_ = rp + ahead;
    wire [3:0] c_end = cp[3:0] - 4'd1, v_end = vp[3:0] - 4'd1;
    `IF_THEN(t_fine, !loose && fine != 5'd0, last[c_end])            // what is good ends with the end of an object
    `IF_THEN(t_seen, !loose_v && seen != 5'd0, last[v_end])            // and so does what thread 1 can see
    `IF_THEN(t_between, !loose_v && seen == 5'd0, n == 5'd0)
    `IF_THEN(t_loose, fine == seen, loose == loose_v)
    `IF_THEN(t_size, follow && raced && proven, nth < size && size <= 6'd16 && final_ == (nth + 6'd1 == size))
    `IF_THEN(t_new, follow && raced && !proven, nth < came && {1'b0, ahead} == {1'b0, fine} + nth)
    `IF_THEN(t_first, follow && raced && mark, nth == 6'd0)
    wire [3:0] front = at_[3:0] - 4'(nth) - 4'd1;                   // the word in front of its object
    `IF_THEN(t_ends, fair && follow && raced && {1'b0, ahead} > nth, last[front])
    `IF_THEN(t_begun, fair && follow && raced && {1'b0, ahead} <= nth, {1'b0, n} == nth - 6'(ahead))
    // the marks, turned so that bit 0 is that of the first word of its object, or of the first one that nobody has judged: one shifter for all of them, which a solver can handle
    wire [3:0]  from = at_[3:0] - 4'(nth);
    wire [15:0] of_it = 16'({last, last} >> from), open = 16'({last, last} >> cp[3:0]);
    wire [5:0]  gone_ = {1'b0, ahead} < nth ? nth - 6'(ahead) : 6'd0;                            // so many of its object have left before it
    `IF_THEN(t_inner, follow && raced && nth < 6'd16, ((of_it & ~(16'hFFFF << nth[3:0])) >> gone_) == 16'd0)           // those between its first one and this one are no ends
    `IF_THEN(t_open, on, (open & 16'(~(17'h1FFFF << 5'(held - fine)))) == 16'd0)                // and nobody knows yet where the object ends that is on its way

    `REACH(c_third, now && nth == 6'd2 && size == 6'd3 && val == 8'hA5)
    `REACH(c_behind, now && nth == 6'd1 && size == 6'd2 && $past(takes && q[8], 2))      // of a second object, right behind the first one
    `REACH(c_warned, now && q[14] && !q[8])
    `REACH(c_relayed, now && written && nth == 6'd1 && size == 6'd2 && $past(takes && !q[8], 3) && $past(takes && q[8], 2) && !$past(follow, 5))      // an object of a program, of two words or more, right in front of it
    `REACH(c_loose, follow && raced && !fair && gone && ahead == 5'd0 && {1'b0, n} != nth)
    logic astray;                            // thread 1 has got a word of a race in the wrong place
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) astray <= 1'b0;
        else        astray <= !clr && (astray || (follow && raced && !fair && gone && ahead == 5'd0 && {1'b0, n} != nth));
    `REACH(c_again, now && astray && nth == 6'd1)                    // and then one in the right place, of a later object
endmodule

bind thread_bridge taker_props u_taker (.clk, .rst_n, .clr, .we, .on, .re, .lead, .win, .wd, .crc_len, .q, .cp, .vp, .rp, .last,
    .pick(u_bridge_props.pick), .follow(u_bridge_props.follow), .raced(u_bridge_props.raced), .final_(u_bridge_props.final_), .mark(u_bridge_props.mark), .proven(u_bridge_props.proven),
    .crosses(u_bridge_props.crosses), .room(u_bridge_props.room), .fails(u_bridge_props.fails), .judged(u_bridge_props.judged), .gone(u_bridge_props.gone), .val(u_bridge_props.val),
    .ahead(u_bridge_props.ahead), .held(u_bridge_props.held), .fine(u_bridge_props.fine), .seen(u_bridge_props.seen), .fine_n(u_bridge_props.fine_n), .came(u_bridge_props.came));

`default_nettype wire
