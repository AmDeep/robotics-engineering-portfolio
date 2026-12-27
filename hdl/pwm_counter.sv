module pwm_counter #(
    parameter integer PERIOD_CYCLES = 50
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic [15:0] duty_basis_points,
    output logic        pwm_out
);
    localparam integer COUNTER_WIDTH =
        (PERIOD_CYCLES > 1) ? $clog2(PERIOD_CYCLES) : 1;

    logic [COUNTER_WIDTH-1:0] counter;
    logic [31:0] clamped_duty;
    logic [31:0] high_cycles;

    always_comb begin
        clamped_duty = (duty_basis_points > 16'd10000)
            ? 32'd10000 : {16'd0, duty_basis_points};
        high_cycles = ((PERIOD_CYCLES * clamped_duty) + 32'd5000) / 32'd10000;
        pwm_out = (counter < high_cycles);
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            counter <= '0;
        else if (counter == PERIOD_CYCLES - 1)
            counter <= '0;
        else
            counter <= counter + 1'b1;
    end
endmodule
