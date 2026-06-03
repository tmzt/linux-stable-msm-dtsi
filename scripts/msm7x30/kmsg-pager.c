// SPDX-License-Identifier: GPL-2.0
/*
 * kmsg-pager: follow /dev/kmsg with built-in paging, so a kernel-log
 * viewer on tty1 keeps growing as new printks arrive but still lets you
 * scroll back. Built specifically for MSM7x30 bring-up where fbcon
 * scrollback was removed upstream and ttyGS0 (USB CDC-ACM) is the only
 * sometimes-working diagnostic channel.
 *
 * Behaviour:
 *   - opens /dev/kmsg and lseek(0, SEEK_DATA) to start from the first
 *     entry currently in the kernel ring (so the user sees boot history)
 *   - reads new entries non-blocking; each record looks like
 *       "<prio>,<seq>,<ts_us>,<flags>;<message>\n"
 *     and we keep only the message portion
 *   - maintains a fixed-size ring buffer of the most recent N lines
 *   - by default sticks to the tail (auto-scroll), redrawing on each
 *     new printk; PgUp / PgDn jump half a screen, Home jumps to the
 *     oldest buffered line, End re-enters tail-follow mode
 *   - q or Ctrl-C exits and restores cooked-mode tty
 *
 * Keys (read from stdin in raw mode):
 *   PgUp           ESC [ 5 ~
 *   PgDn           ESC [ 6 ~
 *   Home           ESC [ H   or ESC [ 1 ~
 *   End            ESC [ F   or ESC [ 4 ~
 *   q              quit
 *   r              redraw
 *
 * Static-linked busybox-style C. No curses, no termcap -- straight ANSI
 * CSI codes (CSI 2 J = clear, CSI H = home).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#ifndef SEEK_DATA
# define SEEK_DATA 3
#endif

#define KMSG_PATH		"/dev/kmsg"
#define LINE_MAX_LEN		256
#define DEFAULT_RING_SIZE	2048

static struct termios saved_term;
static int term_saved;

static volatile sig_atomic_t want_exit;

static void on_sigint(int sig)
{
	(void)sig;
	want_exit = 1;
}

static void restore_term(void)
{
	if (term_saved)
		tcsetattr(STDIN_FILENO, TCSANOW, &saved_term);
	/* Show cursor again, clear, home. */
	fputs("\x1b[?25h\x1b[2J\x1b[H", stdout);
	fflush(stdout);
}

static int setup_term(void)
{
	struct termios raw;

	if (tcgetattr(STDIN_FILENO, &saved_term) < 0)
		return -1;
	term_saved = 1;
	raw = saved_term;
	raw.c_lflag &= ~(ICANON | ECHO | ISIG);
	raw.c_iflag &= ~(IXON | ICRNL);
	raw.c_cc[VMIN] = 0;
	raw.c_cc[VTIME] = 0;
	if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) < 0)
		return -1;
	/* Hide cursor while we redraw, clear, home. */
	fputs("\x1b[?25l\x1b[2J\x1b[H", stdout);
	fflush(stdout);
	atexit(restore_term);
	return 0;
}

struct ring {
	char	**lines;	/* circular array of strdup'd messages */
	int	size;		/* capacity */
	int	count;		/* number of valid entries (<= size) */
	int	tail;		/* index where the next line gets written */
};

static int ring_init(struct ring *r, int size)
{
	r->lines = calloc(size, sizeof(char *));
	if (!r->lines)
		return -1;
	r->size = size;
	r->count = 0;
	r->tail = 0;
	return 0;
}

static void ring_push(struct ring *r, const char *line)
{
	char *dup = strdup(line);
	if (!dup)
		return;
	free(r->lines[r->tail]);
	r->lines[r->tail] = dup;
	r->tail = (r->tail + 1) % r->size;
	if (r->count < r->size)
		r->count++;
}

/* logical index 0 = oldest, count-1 = newest */
static const char *ring_get(struct ring *r, int idx)
{
	int phys;

	if (idx < 0 || idx >= r->count)
		return NULL;
	if (r->count < r->size)
		phys = idx;
	else
		phys = (r->tail + idx) % r->size;
	return r->lines[phys];
}

static void parse_kmsg_record(char *buf, ssize_t n, char *out, size_t out_sz)
{
	char *sep, *nl;
	size_t len;

	/* Trim trailing newlines and key=value continuation lines. */
	nl = memchr(buf, '\n', n);
	if (nl)
		*nl = '\0';
	else if ((size_t)n < out_sz)
		buf[n] = '\0';
	else
		buf[out_sz - 1] = '\0';

	sep = strchr(buf, ';');
	if (sep)
		sep++;	/* skip the metadata + ';' */
	else
		sep = buf;

	len = strlen(sep);
	if (len >= out_sz)
		len = out_sz - 1;
	memcpy(out, sep, len);
	out[len] = '\0';
}

struct view {
	int rows;	/* terminal rows */
	int cols;	/* terminal cols (for clipping) */
	int top;	/* logical ring index at top of visible window */
	int follow;	/* if true, top auto-snaps to (count - rows) */
};

static void view_query_size(struct view *v)
{
	struct winsize ws = {0};
	if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_row > 2) {
		v->rows = ws.ws_row - 1;	/* leave a status line */
		v->cols = ws.ws_col ? ws.ws_col : 80;
	} else {
		v->rows = 49;	/* fbcon 60x50 default */
		v->cols = 60;
	}
}

static void view_redraw(struct view *v, struct ring *r)
{
	int i, idx;
	const char *line;

	/* Clear + home cursor. */
	fputs("\x1b[2J\x1b[H", stdout);

	if (v->follow) {
		v->top = r->count - v->rows;
		if (v->top < 0)
			v->top = 0;
	}
	if (v->top < 0)
		v->top = 0;
	if (v->top > r->count - 1)
		v->top = r->count - 1;
	if (v->top < 0)
		v->top = 0;

	for (i = 0; i < v->rows; i++) {
		idx = v->top + i;
		if (idx >= r->count)
			break;
		line = ring_get(r, idx);
		if (!line)
			break;
		/* Clip to terminal width; leave a newline. */
		if (v->cols > 0 && (int)strlen(line) > v->cols)
			printf("%.*s\n", v->cols, line);
		else
			printf("%s\n", line);
	}

	/* Status line: bottom of screen, inverse video. */
	fputs("\x1b[7m", stdout);
	printf("[kmsg-pager] %d/%d  %s  Up/Dn PgUp/PgDn Home End q",
	       v->top + v->rows > r->count ? r->count : v->top + v->rows,
	       r->count,
	       v->follow ? "tail" : "paged");
	fputs("\x1b[0m", stdout);
	fflush(stdout);
}

static int handle_input(struct view *v, struct ring *r)
{
	unsigned char ch;
	ssize_t n;

	for (;;) {
		n = read(STDIN_FILENO, &ch, 1);
		if (n <= 0)
			return 0;

		if (ch == 'q')
			return 1;
		if (ch == 'r') {
			view_redraw(v, r);
			continue;
		}
		if (ch == '\x1b') {
			unsigned char a = 0, b = 0, c = 0;
			(void)read(STDIN_FILENO, &a, 1);
			if (a != '[')
				continue;
			(void)read(STDIN_FILENO, &b, 1);
			if (b == '5' || b == '6' || b == '1' || b == '4') {
				/* CSI 5~ / 6~ / 1~ / 4~ -- consume the '~'. */
				(void)read(STDIN_FILENO, &c, 1);
			}
			switch (b) {
			case '5': /* PgUp */
				v->follow = 0;
				v->top -= v->rows / 2;
				if (v->top < 0)
					v->top = 0;
				break;
			case '6': /* PgDn */
				v->top += v->rows / 2;
				if (v->top + v->rows >= r->count) {
					v->follow = 1;
				}
				break;
			case 'A': /* Up arrow -- one line back */
				v->follow = 0;
				v->top -= 1;
				if (v->top < 0)
					v->top = 0;
				break;
			case 'B': /* Down arrow -- one line forward */
				v->top += 1;
				if (v->top + v->rows >= r->count) {
					v->follow = 1;
				}
				break;
			case 'H': /* Home */
			case '1':
				v->follow = 0;
				v->top = 0;
				break;
			case 'F': /* End */
			case '4':
				v->follow = 1;
				break;
			default:
				break;
			}
			view_redraw(v, r);
		}
	}
}

int main(int argc, char **argv)
{
	struct ring ring;
	struct view view = { .follow = 1 };
	struct pollfd pfds[2];
	int kfd, ring_size = DEFAULT_RING_SIZE;
	char raw[LINE_MAX_LEN], msg[LINE_MAX_LEN];
	ssize_t n;
	int new_lines = 0;

	if (argc > 1)
		ring_size = atoi(argv[1]);
	if (ring_size < 64)
		ring_size = DEFAULT_RING_SIZE;

	if (ring_init(&ring, ring_size) < 0) {
		fprintf(stderr, "kmsg-pager: ring alloc failed\n");
		return 1;
	}

	kfd = open(KMSG_PATH, O_RDONLY | O_NONBLOCK);
	if (kfd < 0) {
		fprintf(stderr, "kmsg-pager: open(%s): %s\n",
			KMSG_PATH, strerror(errno));
		return 1;
	}
	/* SEEK_DATA on /dev/kmsg jumps to the first entry the buffer still
	 * has -- exactly what we want for "history + follow". */
	(void)lseek(kfd, 0, SEEK_DATA);

	if (setup_term() < 0) {
		fprintf(stderr, "kmsg-pager: setup_term failed\n");
		close(kfd);
		return 1;
	}

	view_query_size(&view);
	signal(SIGINT, on_sigint);
	signal(SIGTERM, on_sigint);

	view_redraw(&view, &ring);

	while (!want_exit) {
		pfds[0].fd = kfd;
		pfds[0].events = POLLIN;
		pfds[1].fd = STDIN_FILENO;
		pfds[1].events = POLLIN;
		if (poll(pfds, 2, 1000) < 0) {
			if (errno == EINTR)
				continue;
			break;
		}

		new_lines = 0;
		while ((n = read(kfd, raw, sizeof(raw) - 1)) > 0) {
			raw[n] = '\0';
			parse_kmsg_record(raw, n, msg, sizeof(msg));
			ring_push(&ring, msg);
			new_lines++;
		}
		if (n < 0 && errno == EPIPE) {
			/* Ring overran us; SEEK_DATA again to resync. */
			(void)lseek(kfd, 0, SEEK_DATA);
		}

		if (pfds[1].revents & POLLIN) {
			if (handle_input(&view, &ring))
				break;
		}

		if (new_lines)
			view_redraw(&view, &ring);
	}

	close(kfd);
	return 0;
}
