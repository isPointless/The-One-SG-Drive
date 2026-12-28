#pragma once
#include <stdint.h>

// Coordinates relative to the centre of a 224 x 100 court.
struct Pong {
    static constexpr int halfWidth = 112, halfHeight = 50, paddleRadius = 23;
    static constexpr int cols = 8, count = 3 * cols, width = 25, height = 7;
    static constexpr int left(int i) { return -110 + (i % cols) * 28; }
    static constexpr int top(int i) { return -46 + (i / cols) * 10; }
    int x = 0, y = 40, vx = 2, vy = -2, paddle = 0;
    unsigned score = 0, lives = 3;
    uint32_t blocks = (1u << count) - 1;
    bool playing = false;
    uint32_t last = 0;

    void hitBlock(int oldX, int oldY) {
        for(int i = 0; i < count; ++i) {
            if(!(blocks & (1u << i))) continue;
            const int l = left(i) - 3, r = left(i) + width + 3;
            const int t = top(i) - 3, b = top(i) + height + 3;
            if(x <= l || x >= r || y <= t || y >= b) continue;
            if(oldY <= t || oldY >= b) {
                y = oldY;
                vy = -vy;
            } else {
                x = oldX;
                vx = -vx;
            }
            blocks &= ~(1u << i);
            ++score;
            if(!blocks) playing = false;
            return;
        }
    }

    bool tick(uint32_t now, int steps, bool click) {
        if(!playing && (!lives || !blocks)) {
            if(!click) return false;
            *this = Pong{};
        }
        paddle += steps * 9;
        constexpr int edge = halfWidth - paddleRadius;
        if(paddle > edge) paddle = edge;
        if(paddle < -edge) paddle = -edge;
        if(!playing) {
            x = paddle;
            y = 40;
            if(click) {
                vx = paddle > 0 ? -2 : 2;
                vy = -2;
                playing = true;
                last = now;
            }
            return click || steps != 0;
        }
        if(now - last < 36) return steps != 0;
        last = now;
        const int oldX = x, oldY = y;
        x += vx;
        y += vy;
        if(x >= halfWidth - 3 || x <= 3 - halfWidth) {
            x = vx > 0 ? halfWidth - 3 : 3 - halfWidth;
            vx = -vx;
        }
        if(y <= 3 - halfHeight) {
            y = 3 - halfHeight;
            vy = -vy;
        }
        hitBlock(oldX, oldY);
        if(y >= halfHeight - 3) {
            y = halfHeight - 3;
            const int offset = x - paddle;
            if(offset < -paddleRadius - 3 || offset > paddleRadius + 3) {
                --lives;
                playing = false;
            } else {
                vy = -2;
                // Aim with the contact point. Centre hits give a steeper return.
                if(offset < -6) vx = -2;
                else if(offset > 6) vx = 2;
                else vx = vx < 0 ? -1 : 1;
            }
        }
        return true;
    }
};

extern Pong pong;
