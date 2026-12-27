.syntax unified
.cpu cortex-m3
.thumb

.text
.align 2
.global portfolio_armv7m_add
.type portfolio_armv7m_add, %function
portfolio_armv7m_add:
    adds r0, r0, r1
    bx lr
.size portfolio_armv7m_add, .-portfolio_armv7m_add
