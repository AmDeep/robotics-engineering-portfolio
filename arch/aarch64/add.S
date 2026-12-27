// AArch64 Linux ABI example: int64_t add(int64_t x0, int64_t x1).
.text
.global portfolio_add_aarch64
.type portfolio_add_aarch64, %function
portfolio_add_aarch64:
    add x0, x0, x1
    ret
.size portfolio_add_aarch64, .-portfolio_add_aarch64
