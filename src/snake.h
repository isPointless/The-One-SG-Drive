#pragma once
#include <stdint.h>

struct Snake {
    static constexpr int cols = 22, rows = 10, capacity = cols * rows;
    uint8_t body[capacity] = {116, 115, 114};
    int length = 3, food = 125, direction = 0, turn = 0;
    uint32_t last = 0;
    bool playing = false;

    bool occupied(int cell, int count) const {
        for(int i = 0; i < count; ++i)
            if(body[i] == cell) return true;
        return false;
    }

    bool tick(uint32_t now, int steps, bool click) {
        if(!playing) {
            if(!click) return false;
            *this = Snake{};
            last = now;
            playing = true;
            return true;
        }
        // One quarter-turn per move, even if the encoder sends a burst.
        if(steps && !turn) turn = steps > 0 ? 1 : -1;
        if(now - last < uint32_t(length < 23 ? 260 - 7 * length : 100)) return false;
        last = now;
        direction = (direction + turn + 4) % 4;
        turn = 0;
        const int dx[] = {1, 0, -1, 0}, dy[] = {0, 1, 0, -1};
        const int x = body[0] % cols + dx[direction], y = body[0] / cols + dy[direction];
        const int next = y * cols + x;
        const bool eat = next == food;
        if(x < 0 || x >= cols || y < 0 || y >= rows || occupied(next, length - !eat)) {
            playing = false;
            return true;
        }
        if(eat) ++length;
        for(int i = length - 1; i > 0; --i) body[i] = body[i - 1];
        body[0] = next;
        if(length == capacity) {
            playing = false;
            food = -1;
        } else if(eat) {
            // Search at most one lap, even with just one vacant cell.
            food = (now ^ (now >> 8)) % capacity;
            while(occupied(food, length)) food = (food + 1) % capacity;
        }
        return true;
    }
};

enum class Game { Select, Pong, Snake };
extern Game game;
extern int gameChoice;
extern Snake snake;
