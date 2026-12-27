module tb_pwm_counter;
    logic clk = 1'b0;
    logic reset_n = 1'b0;
    logic [15:0] duty_basis_points = 16'd0;
    logic pwm_out;
    integer high_count;
    integer sample;

    always #5 clk = ~clk;

    pwm_counter #(.PERIOD_CYCLES(50)) dut (
        .clk(clk),
        .reset_n(reset_n),
        .duty_basis_points(duty_basis_points),
        .pwm_out(pwm_out)
    );

    task automatic measure_duty(input integer expected_high_cycles);
        begin
            high_count = 0;
            for (sample = 0; sample < 50; sample = sample + 1) begin
                @(negedge clk);
                if (pwm_out) high_count = high_count + 1;
            end
            if (high_count != expected_high_cycles) begin
                $display("FAIL: expected %0d high cycles, got %0d",
                         expected_high_cycles, high_count);
                $fatal(1);
            end
            $display("PASS: %0d/50 cycles high", high_count);
        end
    endtask

    initial begin
        repeat (2) @(negedge clk);
        reset_n = 1'b1;
        duty_basis_points = 16'd0;
        measure_duty(0);
        duty_basis_points = 16'd6000;
        measure_duty(30);
        duty_basis_points = 16'd10000;
        measure_duty(50);
        duty_basis_points = 16'd12000;
        measure_duty(50);
        $display("All PWM RTL checks passed.");
        $finish;
    end
endmodule
