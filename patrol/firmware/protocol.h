#ifndef PATROL_PROTOCOL_H
#define PATROL_PROTOCOL_H
#include "control.h"
#include "journal.h"
#define REPLY_SIZE 896
typedef struct {
    unsigned seq;
    char action;
#ifdef PATROL_COMPRESS
    char map_op;
#endif
    int x, y, route_id, route_index;
    int pwm;
    bool sonar_bypass, manual_warning;
    bool extended, full, peripherals, diagnostics, precise_heading, sonar_profile;
} Request;
bool parse_request(const char *line, Request *request);
void apply_request(Car *car, const Request *request, uint32_t now);
int telemetry(char reply[REPLY_SIZE], const Car *car, const Request *request, Event event, bool log_failed, uint32_t *trace_cursor);
#endif
