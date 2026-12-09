#ifndef TERMINAL_STYLE_H
#define TERMINAL_STYLE_H

#include <stdarg.h>
#include <stdio.h>
#include <unistd.h>

/* Match the ACARS console's ANSI palette while leaving redirected data plain. */
#define TERM_RESET "\033[0m"
#define TERM_CYAN "\033[36m"
#define TERM_GREEN "\033[32m"
#define TERM_YELLOW "\033[33m"
#define TERM_RED "\033[31m"
#define TERM_RED_BOLD "\033[1;31m"
#define TERM_WHITE "\033[37m"
#define TERM_GRAY "\033[90m"

static inline void terminalStyleBegin(FILE *stream, const char *color)
{
    if (isatty(fileno(stream))) fputs(color, stream);
}

static inline void terminalStyleEnd(FILE *stream)
{
    if (isatty(fileno(stream))) fputs(TERM_RESET, stream);
}

static inline void terminalPrint(FILE *stream, const char *color,
    const char *format, ...)
{
    va_list args;

    flockfile(stream);
    terminalStyleBegin(stream, color);
    va_start(args, format);
    vfprintf(stream, format, args);
    va_end(args);
    terminalStyleEnd(stream);
    funlockfile(stream);
}

#endif
