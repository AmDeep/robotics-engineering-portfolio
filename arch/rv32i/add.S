.option norvc
.text
.align 2
.globl portfolio_rv32i_add
.type portfolio_rv32i_add, @function
portfolio_rv32i_add:
    add a0, a0, a1
    jalr zero, 0(ra)
.size portfolio_rv32i_add, .-portfolio_rv32i_add
