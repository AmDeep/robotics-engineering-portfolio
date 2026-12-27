library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

entity tb_pwm_counter_vhdl is
end entity;

architecture simulation of tb_pwm_counter_vhdl is
    signal clk : std_logic := '0';
    signal reset_n : std_logic := '0';
    signal duty_basis_points : unsigned(15 downto 0) := (others => '0');
    signal pwm_out : std_logic;
begin
    clk <= not clk after 5 ns;

    dut : entity work.pwm_counter_vhdl
        generic map (PERIOD_CYCLES => 50)
        port map (
            clk => clk,
            reset_n => reset_n,
            duty_basis_points => duty_basis_points,
            pwm_out => pwm_out
        );

    stimulus : process
        procedure measure_duty(expected_high_cycles : natural) is
            variable high_count : natural := 0;
        begin
            for sample in 0 to 49 loop
                wait until falling_edge(clk);
                if pwm_out = '1' then
                    high_count := high_count + 1;
                end if;
            end loop;
            assert high_count = expected_high_cycles
                report "VHDL PWM duty-cycle mismatch" severity failure;
            report "PASS: " & integer'image(high_count) & "/50 cycles high";
        end procedure;
    begin
        wait for 20 ns;
        reset_n <= '1';
        duty_basis_points <= to_unsigned(0, 16);
        measure_duty(0);
        duty_basis_points <= to_unsigned(6000, 16);
        measure_duty(30);
        duty_basis_points <= to_unsigned(10000, 16);
        measure_duty(50);
        duty_basis_points <= to_unsigned(12000, 16);
        measure_duty(50);
        report "All VHDL PWM checks passed.";
        stop;
        wait;
    end process;
end architecture;
