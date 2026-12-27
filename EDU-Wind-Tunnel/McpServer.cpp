#if !defined(ARDUINO) || defined(ESP32)

#include "McpServer.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <cJSON.h>

namespace {

constexpr size_t kLineSize = 128;       // netlink::COMMAND_LINE_SIZE
constexpr int kMaxDepth = 16;

struct Param {
    const char *name;
    const char *type;                   // JSON schema type; nullptr = no parameter
    bool required;
    const char *description;
};

struct Tool {
    const char *name;
    const char *description;
    const char *word;                   // the command; the arguments follow it
    Param params[3];
};

const Tool kTools[] = {
    {"set_target", "Set the target airspeed. The fan starts if it is above 0.", "",
     {{"speed", "number", true, "Airspeed in m/s; 0 stops the fan"}}},
    {"stop", "Stop the fan and abort an active auto-tune.", "stop", {}},
    {"set_gains", "Set the PID gains.", "tune",
     {{"kp", "number", true, "Proportional gain"},
      {"ki", "number", true, "Integral gain"},
      {"kd", "number", true, "Derivative gain"}}},
    {"relay_tune", "Start the relay auto-tune. It drives the fan and needs a target speed. Give both PWM values or none.",
     "tune",
     {{"low", "integer", false, "Low fan PWM, 1-255"}, {"high", "integer", false, "High fan PWM, 1-255"}}},
    {"start_stune", "Start the sTune step-response auto-tune. It drives the fan and needs a target speed.", "stune", {}},
    {"calibrate", "Stop the fan and zero the differential pressure sensor. This takes about 30 s.", "recal",
     {{"samples", "integer", false, "Number of samples"}}},
    {"set_average", "Set the length of the pressure moving average.", "avg",
     {{"samples", "integer", true, "Number of samples, 1-50"}}},
    {"get_status",
     "Read airspeed V and target SP (m/s), fan PWM, differential pressure P and barometer Baro (Pa), "
     "Temp (C), air density, mode and gains as key=value pairs.",
     "status", {}},
    {"send_command", "Send one line of the serial command set, for example help.", "",
     {{"command", "string", true, "The command line"}}},
};

// cJSON parses recursively, so deep nesting could overflow the task's stack.
bool tooDeep(const char *s) {
    int depth = 0;
    bool text = false;
    for (; *s; ++s) {
        if (text) {
            if (*s == '\\' && s[1]) ++s;
            else if (*s == '"') text = false;
        } else if (*s == '"') {
            text = true;
        } else if (*s == '{' || *s == '[') {
            if (++depth > kMaxDepth) return true;
        } else if (*s == '}' || *s == ']') {
            --depth;
        }
    }
    return false;
}

void addError(cJSON *reply, int code, const char *message) {
    cJSON *error = cJSON_AddObjectToObject(reply, "error");
    cJSON_AddNumberToObject(error, "code", code);
    cJSON_AddStringToObject(error, "message", message);
}

void addTools(cJSON *result) {
    cJSON *tools = cJSON_AddArrayToObject(result, "tools");
    for (const Tool &t : kTools) {
        cJSON *tool = cJSON_CreateObject();
        cJSON_AddItemToArray(tools, tool);
        cJSON_AddStringToObject(tool, "name", t.name);
        cJSON_AddStringToObject(tool, "description", t.description);
        cJSON *schema = cJSON_AddObjectToObject(tool, "inputSchema");
        cJSON_AddStringToObject(schema, "type", "object");
        cJSON *properties = cJSON_AddObjectToObject(schema, "properties");
        cJSON *required = cJSON_AddArrayToObject(schema, "required");
        for (const Param &p : t.params) {
            if (!p.type) break;
            cJSON *property = cJSON_AddObjectToObject(properties, p.name);
            cJSON_AddStringToObject(property, "type", p.type);
            cJSON_AddStringToObject(property, "description", p.description);
            if (p.required) cJSON_AddItemToArray(required, cJSON_CreateString(p.name));
        }
    }
}

// Writes the command line of a tool call. Returns an error text or nullptr.
const char *buildLine(const Tool &t, const cJSON *arguments, char (&line)[kLineSize]) {
    size_t n = (size_t)snprintf(line, sizeof(line), "%s", t.word);
    bool skipped = false;
    for (const Param &p : t.params) {
        if (!p.type) break;
        const cJSON *value = cJSON_GetObjectItemCaseSensitive(arguments, p.name);
        if (!value || cJSON_IsNull(value)) {
            if (p.required) return "A required argument is missing";
            skipped = true;
            continue;
        }
        if (skipped) return "Give all optional arguments or none";
        char text[kLineSize];
        if (p.type[0] == 's') {
            if (!cJSON_IsString(value)) return "The argument must be a string";
            if (strlen(value->valuestring) >= sizeof(text)) return "The command is too long";
            strcpy(text, value->valuestring);
            for (const char *c = text; *c; ++c) {
                if ((unsigned char)*c < 0x20) return "Send one command line without control characters";
            }
        } else {
            double number = value->valuedouble;
            if (!cJSON_IsNumber(value) || !(fabs(number) <= 1e6)) return "The argument must be a number up to 1000000";
            bool integer = p.type[0] == 'i';
            if (integer && number != floor(number)) return "The argument must be an integer";
            // The firmware does not accept an exponent.
            snprintf(text, sizeof(text), integer ? "%.0f" : "%.6f", number);
        }
        int added = snprintf(line + n, sizeof(line) - n, "%s%s", n ? " " : "", text);
        if (added < 0 || (size_t)added >= sizeof(line) - n) return "The command is too long";
        n += (size_t)added;
    }
    // relay_tune: one PWM value alone is not a command.
    if (skipped && n > strlen(t.word)) return "Give all optional arguments or none";
    return nullptr;
}

void callTool(cJSON *reply, const cJSON *params, mcp::RunCommand run, void *context) {
    const char *name = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(params, "name"));
    const Tool *tool = nullptr;
    for (const Tool &t : kTools) {
        if (name && strcmp(name, t.name) == 0) tool = &t;
    }
    if (!tool) {
        addError(reply, -32602, "Unknown tool");
        return;
    }
    char line[kLineSize];
    const char *error = buildLine(*tool, cJSON_GetObjectItemCaseSensitive(params, "arguments"), line);
    const char *text = error ? error : run(line, context);
    cJSON *result = cJSON_AddObjectToObject(reply, "result");
    cJSON *content = cJSON_AddArrayToObject(result, "content");
    cJSON *item = cJSON_CreateObject();
    cJSON_AddItemToArray(content, item);
    cJSON_AddStringToObject(item, "type", "text");
    cJSON_AddStringToObject(item, "text", text);
    cJSON_AddBoolToObject(result, "isError", error || strstr(text, "[ERROR]") || strstr(text, "[BUSY]"));
}

void initialize(cJSON *reply, const cJSON *params) {
    static const char *const versions[] = {"2025-11-25", "2025-06-18", "2025-03-26"};
    const char *asked = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(params, "protocolVersion"));
    const char *version = versions[0];
    for (const char *v : versions) {
        if (asked && strcmp(asked, v) == 0) version = v;
    }
    cJSON *result = cJSON_AddObjectToObject(reply, "result");
    cJSON_AddStringToObject(result, "protocolVersion", version);
    cJSON_AddObjectToObject(cJSON_AddObjectToObject(result, "capabilities"), "tools");
    cJSON *info = cJSON_AddObjectToObject(result, "serverInfo");
    cJSON_AddStringToObject(info, "name", "edu-wind-tunnel");
    cJSON_AddStringToObject(info, "version", "1");
    cJSON_AddStringToObject(result, "instructions",
                            "Controls a real wind tunnel fan. The fan keeps running until stop or a target of 0. "
                            "During a tune only stop and get_status work.");
}

}  // namespace

namespace mcp {

char *handle(const char *body, RunCommand run, void *context, bool &outOfMemory) {
    outOfMemory = false;
    cJSON *message = tooDeep(body) ? nullptr : cJSON_Parse(body);
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(message, "id");
    const char *method = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(message, "method"));
    if (cJSON_IsObject(message) && !id) {   // a notification: no reply
        cJSON_Delete(message);
        return nullptr;
    }

    cJSON *reply = cJSON_CreateObject();
    cJSON_AddStringToObject(reply, "jsonrpc", "2.0");
    bool validId = cJSON_IsString(id) || cJSON_IsNumber(id);
    cJSON_AddItemToObject(reply, "id", validId ? cJSON_Duplicate(id, true) : cJSON_CreateNull());
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(message, "params");
    if (!message) addError(reply, -32700, "Parse error");
    else if (!validId || !method) addError(reply, -32600, "Invalid request");
    else if (strcmp(method, "initialize") == 0) initialize(reply, params);
    else if (strcmp(method, "ping") == 0) cJSON_AddObjectToObject(reply, "result");
    else if (strcmp(method, "tools/list") == 0) addTools(cJSON_AddObjectToObject(reply, "result"));
    else if (strcmp(method, "tools/call") == 0) callTool(reply, params, run, context);
    else addError(reply, -32601, "Method not found");

    char *text = cJSON_PrintUnformatted(reply);
    cJSON_Delete(reply);
    cJSON_Delete(message);
    outOfMemory = !text;
    return text;
}

}  // namespace mcp

#endif
