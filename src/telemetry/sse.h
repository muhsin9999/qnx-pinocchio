/*
 * sse.h - tiny HTTP server: serves the files in one folder, a Server-Sent
 * Events stream (/events) and a small JSON API (/api/...). Portable POSIX (pthreads + sockets), used both
 * by the QNX telemetry process and the Linux replay tool.
 */
#ifndef SSE_H
#define SSE_H

#include <stddef.h>

/* Start the server on the given TCP port, serving files from www_dir
 * ("/" is www_dir/index.html).
 * Returns 0 on success. Runs in its own threads. */
int sse_start(int port, const char *www_dir);

/* Queue one event for every connected browser (non-blocking, drops the
 * oldest events if a browser falls behind). data must be one line of JSON. */
void sse_publish(const char *event, const char *data);

/* Optional handler for GET /api/... requests (target is the path with any
 * query string). Writes a JSON body into out and returns an HTTP status. */
typedef int (*sse_api_fn)(const char *target, char *out, size_t n);
void sse_set_api(sse_api_fn fn);

#endif
