// Option B: Morse Code Encoder using FSM
//
// Encodes the first 8 letters (A-H) into Morse code on LEDR0.
// Dots = 0.5s pulse, Dashes = 1.5s pulse, gap between symbols = 0.5s off.
//
// Inputs:
//   clk      -> CLOCK_50 (50 MHz)
//   reset_n  -> KEY0 (active-low asynchronous reset)
//   start    -> KEY1 (active-low, press to begin encoding)
//   sw       -> SW[2:0] letter selection (000=A, 001=B, ..., 111=H)
//
// Output:
//   led      -> LEDR[0] Morse code output
//
// Morse patterns (A-H):
//   A: .-      (dot, dash)           = 2 symbols
//   B: -...    (dash, dot, dot, dot) = 4 symbols
//   C: -.-.    (dash, dot, dash, dot)= 4 symbols
//   D: -..     (dash, dot, dot)      = 3 symbols
//   E: .       (dot)                 = 1 symbol
//   F: ..-.    (dot, dot, dash, dot) = 4 symbols
//   G: --.     (dash, dash, dot)     = 3 symbols
//   H: ....    (dot, dot, dot, dot)  = 4 symbols
//
// Design approach:
//   - A shift register holds the Morse pattern (1=dash, 0=dot), MSB first.
//   - A length counter tracks how many symbols remain.
//   - A half-second counter provides the timing base.
//   - An FSM controls loading, outputting symbols, and gaps.

module morse_encoder (
    input wire       clk,
    input wire       reset_n,   // KEY0, active low
    input wire       start,     // KEY1, active low (press to trigger)
    input wire [2:0] sw,        // SW2-SW0, letter select
    output reg       led        // LEDR0, Morse output
);

    // -------------------------------------------------------
    // Timing: 50 MHz clock
    // Half second = 25,000,000 cycles
    // -------------------------------------------------------
    localparam HALF_SEC = 26'd25_000_000;

    // -------------------------------------------------------
    // FSM states
    // -------------------------------------------------------
    localparam IDLE     = 3'd0;  // waiting for start
    localparam LOAD     = 3'd1;  // load pattern from letter selection
    localparam SYMBOL   = 3'd2;  // output a dot or dash (LED on)
    localparam GAP      = 3'd3;  // inter-symbol gap (LED off, 0.5s)
    localparam DONE     = 3'd4;  // finished, return to idle

    reg [2:0]  state;
    reg [25:0] timer;        // half-second counter
    reg [1:0]  half_count;   // counts half-seconds within a symbol (dot=1, dash=3)
    reg [1:0]  half_target;  // 1 for dot, 3 for dash

    // Morse pattern storage
    // We store up to 4 symbols. Each bit: 0=dot, 1=dash. MSB is first symbol.
    reg [3:0]  pattern;      // shift register for dot/dash pattern
    reg [2:0]  sym_remaining;// how many symbols left to output

    // -------------------------------------------------------
    // Letter selection logic
    // Returns {pattern, length} for each letter
    // Pattern is stored MSB-first in top bits of a 4-bit register
    // 0 = dot, 1 = dash
    // -------------------------------------------------------
    reg [3:0] init_pattern;
    reg [2:0] init_length;

    always @(*) begin
        case (sw)
            3'd0: begin // A: .-
                init_pattern = 4'b0100;  // dot, dash, pad, pad
                init_length  = 3'd2;
            end
            3'd1: begin // B: -...
                init_pattern = 4'b1000;  // dash, dot, dot, dot
                init_length  = 3'd4;
            end
            3'd2: begin // C: -.-.
                init_pattern = 4'b1010;  // dash, dot, dash, dot
                init_length  = 3'd4;
            end
            3'd3: begin // D: -..
                init_pattern = 4'b1000;  // dash, dot, dot, pad
                init_length  = 3'd3;
            end
            3'd4: begin // E: .
                init_pattern = 4'b0000;  // dot, pad, pad, pad
                init_length  = 3'd1;
            end
            3'd5: begin // F: ..-.
                init_pattern = 4'b0010;  // dot, dot, dash, dot
                init_length  = 3'd4;
            end
            3'd6: begin // G: --.
                init_pattern = 4'b1100;  // dash, dash, dot, pad
                init_length  = 3'd3;
            end
            3'd7: begin // H: ....
                init_pattern = 4'b0000;  // dot, dot, dot, dot
                init_length  = 3'd4;
            end
            default: begin
                init_pattern = 4'b0000;
                init_length  = 3'd0;
            end
        endcase
    end

    // -------------------------------------------------------
    // Main FSM
    // -------------------------------------------------------
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state         <= IDLE;
            timer         <= 26'd0;
            half_count    <= 2'd0;
            half_target   <= 2'd0;
            pattern       <= 4'd0;
            sym_remaining <= 3'd0;
            led           <= 1'b0;
        end else begin
            case (state)
                // -----------------------------------------
                IDLE: begin
                    led <= 1'b0;
                    if (start == 1'b0) begin
                        // KEY1 pressed (active low)
                        state <= LOAD;
                    end
                end

                // -----------------------------------------
                LOAD: begin
                    pattern       <= init_pattern;
                    sym_remaining <= init_length;
                    timer         <= 26'd0;
                    half_count    <= 2'd0;
                    // Determine duration of first symbol
                    // MSB of init_pattern is the first symbol
                    if (init_pattern[3] == 1'b1)
                        half_target <= 2'd3;  // dash = 3 half-seconds
                    else
                        half_target <= 2'd1;  // dot  = 1 half-second
                    led   <= 1'b1;            // turn LED on immediately
                    state <= SYMBOL;
                end

                // -----------------------------------------
                SYMBOL: begin
                    // LED is ON, counting half-seconds
                    led <= 1'b1;
                    if (timer >= HALF_SEC - 1) begin
                        timer <= 26'd0;
                        if (half_count + 1 >= half_target) begin
                            // This symbol is done
                            half_count    <= 2'd0;
                            sym_remaining <= sym_remaining - 3'd1;
                            pattern       <= {pattern[2:0], 1'b0}; // shift left
                            if (sym_remaining - 3'd1 == 3'd0) begin
                                // No more symbols
                                state <= DONE;
                            end else begin
                                // Go to inter-symbol gap
                                state <= GAP;
                            end
                        end else begin
                            half_count <= half_count + 2'd1;
                        end
                    end else begin
                        timer <= timer + 26'd1;
                    end
                end

                // -----------------------------------------
                GAP: begin
                    // LED is OFF for one half-second gap
                    led <= 1'b0;
                    if (timer >= HALF_SEC - 1) begin
                        timer      <= 26'd0;
                        half_count <= 2'd0;
                        // Determine duration of next symbol
                        // After the shift in SYMBOL state, the next symbol
                        // is now in pattern[3]
                        if (pattern[3] == 1'b1)
                            half_target <= 2'd3; // dash
                        else
                            half_target <= 2'd1; // dot
                        led   <= 1'b1;
                        state <= SYMBOL;
                    end else begin
                        timer <= timer + 26'd1;
                    end
                end

                // -----------------------------------------
                DONE: begin
                    led   <= 1'b0;
                    state <= IDLE;
                end

                // -----------------------------------------
                default: begin
                    state <= IDLE;
                    led   <= 1'b0;
                end
            endcase
        end
    end

endmodule