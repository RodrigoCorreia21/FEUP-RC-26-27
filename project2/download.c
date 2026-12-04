/*
 * Usage:
 *   ./download ftp://[user:password@]host/path/to/file
 *
 * Example:
 *   ./download ftp://ftp.netlab.fe.up.pt/pub/README
 *
 * Compile:
 *   gcc -Wall -o download download.c
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <netdb.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define FTP_PORT        21
#define MAX_LINE        1024
#define MAX_URL         2048
#define MAX_PATH        1024

/* ---------- Utility functions ---------- */

/* Read a line from a socket, including CRLF, into buffer. */
int read_line(int sockfd, char *buf, int maxlen)
{
    int i = 0;
    char c;
    while (i < maxlen - 1) {
        int n = recv(sockfd, &c, 1, 0);
        if (n <= 0) {
            if (n == 0) break; /* connection closed */
            return -1;
        }
        buf[i++] = c;
        if (i >= 2 && buf[i - 2] == '\r' && buf[i - 1] == '\n') {
            break;
        }
    }
    buf[i] = '\0';
    return i;
}

/* Send a command to the FTP server. */
int send_cmd(int sockfd, const char *cmd)
{
    char buf[MAX_LINE];
    int len = snprintf(buf, sizeof(buf), "%s\r\n", cmd);
    if (len < 0 || len >= (int)sizeof(buf)) {
        fprintf(stderr, "Command too long.\n");
        return -1;
    }

    int total_sent = 0;
    while (total_sent < len) {
        int n = send(sockfd, buf + total_sent, len - total_sent, 0);
        if (n <= 0) {
            perror("send");
            return -1;
        }
        total_sent += n;
    }
    return 0;
}

/* Read a full FTP reply (handles multi-line replies). */
int read_reply(int sockfd, char *reply, int maxlen)
{
    char line[MAX_LINE];
    int total = 0;
    int code = 0;
    reply[0] = '\0';

    while (1) {
        int n = read_line(sockfd, line, sizeof(line));
        if (n <= 0) return -1;

        /* Append to reply buffer */
        if (total + n < maxlen) {
            strcat(reply, line);
            total += n;
        }

        /* Parse reply code */
        if (sscanf(line, "%d", &code) != 1) {
            return -1;
        }

        /* If the 4th character is a space, this is the final line */
        if (n >= 4 && line[3] == ' ') {
            return code;
        }
        /* If line starts with "123-" it is a continuation; continue */
        if (n >= 4 && line[3] == '-') {
            continue;
        }
        /* Otherwise, treat as final */
        return code;
    }
}

/* Extract the PASV port and IP from the reply. */
int parse_pasv(const char *reply, char *ip, int *port)
{
    /* Example: 227 Entering Passive Mode (193,137,29,15,198,138). */
    const char *p = strchr(reply, '(');
    if (!p) return -1;
    p++;

    int h1, h2, h3, h4, p1, p2;
    if (sscanf(p, "%d,%d,%d,%d,%d,%d",
               &h1, &h2, &h3, &h4, &p1, &p2) != 6) {
        return -1;
    }

    sprintf(ip, "%d.%d.%d.%d", h1, h2, h3, h4);
    *port = p1 * 256 + p2;
    return 0;
}

/* ---------- URL parsing ---------- */

/*
 * Parse FTP URL:
 *   ftp://[user:password@]host/path
 * Stores host, user, password, and path.
 */
int parse_url(const char *url, char *host, char *user, char *pass, char *path)
{
    const char *p = url;
    const char *host_start;
    const char *at;
    const char *slash;

    /* Default credentials */
    strcpy(user, "anonymous");
    strcpy(pass, "anonymous@");

    /* Check scheme */
    if (strncmp(p, "ftp://", 6) != 0) {
        fprintf(stderr, "Only ftp:// URLs are supported.\n");
        return -1;
    }
    p += 6;

    /* Find user:password@ if present */
    at = strchr(p, '@');
    slash = strchr(p, '/');

    if (at && (!slash || at < slash)) {
        /* user:password@ exists */
        const char *colon = memchr(p, ':', at - p);
        if (colon) {
            int ulen = colon - p;
            int plen = at - colon - 1;
            if (ulen >= 256 || plen >= 256) return -1;
            strncpy(user, p, ulen);
            user[ulen] = '\0';
            strncpy(pass, colon + 1, plen);
            pass[plen] = '\0';
        } else {
            int ulen = at - p;
            if (ulen == 0 || ulen >= 256) return -1;
            memcpy(user, p, ulen);
            user[ulen] = '\0';
            pass[0] = '\0';
        }
        p = at + 1;
    }

    /* Host ends at slash or end of string */
    host_start = p;
    slash = strchr(p, '/');
    if (slash) {
        int hlen = slash - host_start;
        if (hlen == 0 || hlen >= 256) return -1;
        if (strlen(slash) >= MAX_PATH) return -1;
        memcpy(host, host_start, hlen);
        host[hlen] = '\0';
        strcpy(path, slash); /* safe: length already verified < MAX_PATH */
    } else {
        if (strlen(host_start) == 0 || strlen(host_start) >= 256) return -1;
        strcpy(host, host_start); /* safe: length already verified < 256 */
        strcpy(path, "/");
    }

    return 0;
}

/* ---------- Main FTP logic ---------- */

int ftp_download(const char *url)
{
    char host[256];
    char user[256];
    char pass[256];
    char path[MAX_PATH];

    if (parse_url(url, host, user, pass, path) != 0) {
        fprintf(stderr, "Failed to parse URL.\n");
        return 1;
    }

    printf("Host: %s\n", host);
    printf("User: %s\n", user);
    printf("Path: %s\n", path);

    /* Resolve host */
    struct hostent *he = gethostbyname(host);
    if (!he) {
        herror("gethostbyname");
        fprintf(stderr, "Phase: DNS resolution failed.\n");
        return 1;
    }

    /* Create control socket */
    int ctrl_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (ctrl_sock < 0) {
        perror("socket");
        return 1;
    }

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(FTP_PORT);
    memcpy(&server_addr.sin_addr, he->h_addr_list[0], he->h_length);

    if (connect(ctrl_sock, (struct sockaddr *)&server_addr,
                sizeof(server_addr)) < 0) {
        perror("connect");
        fprintf(stderr, "Phase: control connection failed.\n");
        close(ctrl_sock);
        return 1;
    }

    char reply[4096];
    int code;

    /* Read greeting */
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 220) {
        fprintf(stderr, "Bad greeting: %d\n%s\n", code, reply);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);

    /* USER */
    char cmd[MAX_LINE];
    snprintf(cmd, sizeof(cmd), "USER %s", user);
    send_cmd(ctrl_sock, cmd);
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 331 && code != 230) {
        fprintf(stderr, "USER failed: %d\n%s\n", code, reply);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);

    /* PASS */
    if (code != 230) {
        snprintf(cmd, sizeof(cmd), "PASS %s", pass);
        send_cmd(ctrl_sock, cmd);
        code = read_reply(ctrl_sock, reply, sizeof(reply));
        if (code != 230) {
            fprintf(stderr, "PASS failed: %d\n%s\n", code, reply);
            close(ctrl_sock);
            return 1;
        }
        printf("Server: %s", reply);
    }

    /* TYPE I (binary) */
    send_cmd(ctrl_sock, "TYPE I");
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 200) {
        fprintf(stderr, "TYPE I failed: %d\n%s\n", code, reply);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);

    /* PASV */
    send_cmd(ctrl_sock, "PASV");
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 227) {
        fprintf(stderr, "PASV failed: %d\n%s\n", code, reply);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);

    char data_ip[64];
    int data_port;
    if (parse_pasv(reply, data_ip, &data_port) != 0) {
        fprintf(stderr, "Failed to parse PASV reply.\n");
        close(ctrl_sock);
        return 1;
    }
    printf("Data connection: %s:%d\n", data_ip, data_port);

    /* Connect to data port */
    int data_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (data_sock < 0) {
        perror("socket");
        close(ctrl_sock);
        return 1;
    }

    struct sockaddr_in data_addr;
    memset(&data_addr, 0, sizeof(data_addr));
    data_addr.sin_family = AF_INET;
    data_addr.sin_port = htons(data_port);
    if (inet_pton(AF_INET, data_ip, &data_addr.sin_addr) <= 0) {
        fprintf(stderr, "Invalid data IP.\n");
        close(data_sock);
        close(ctrl_sock);
        return 1;
    }

    if (connect(data_sock, (struct sockaddr *)&data_addr,
                sizeof(data_addr)) < 0) {
        perror("connect data");
        fprintf(stderr, "Phase: data connection failed.\n");
        close(data_sock);
        close(ctrl_sock);
        return 1;
    }

    /* RETR */
    snprintf(cmd, sizeof(cmd), "RETR %s", path);
    send_cmd(ctrl_sock, cmd);
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 150 && code != 125) {
        fprintf(stderr, "RETR failed: %d\n%s\n", code, reply);
        close(data_sock);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);

    /* Extract filename from path for saving */
    const char *filename = strrchr(path, '/');
    if (filename) filename++;
    else filename = path;
    if (*filename == '\0') filename = "downloaded_file";

    FILE *fp = fopen(filename, "wb");
    if (!fp) {
        perror("fopen");
        close(data_sock);
        close(ctrl_sock);
        return 1;
    }

    /* Receive file data */
    char buf[4096];
    ssize_t n;
    long total = 0;
    int write_err = 0;
    while ((n = recv(data_sock, buf, sizeof(buf), 0)) > 0) {
        if (fwrite(buf, 1, n, fp) != (size_t)n) {
            perror("fwrite");
            write_err = 1;
            break;
        }
        total += n;
    }
    fclose(fp);
    close(data_sock);

    if (n < 0 || write_err) {
        if (n < 0) perror("recv");
        fprintf(stderr, "Phase: file transfer failed.\n");
        close(ctrl_sock);
        return 1;
    }

    /* Read and verify final reply after transfer */
    code = read_reply(ctrl_sock, reply, sizeof(reply));
    if (code != 226 && code != 250) {
        fprintf(stderr, "Phase: transfer completion failed (%d).\n%s\n", code, reply);
        close(ctrl_sock);
        return 1;
    }
    printf("Server: %s", reply);
    printf("Downloaded %ld bytes to '%s'\n", total, filename);

    /* QUIT */
    send_cmd(ctrl_sock, "QUIT");
    read_reply(ctrl_sock, reply, sizeof(reply));

    close(ctrl_sock);
    return 0;
}

/* ---------- Entry point ---------- */

int main(int argc, char *argv[])
{
    if (argc != 2) {
        fprintf(stderr, "Usage: %s ftp://[user:password@]host/path\n", argv[0]);
        return 1;
    }

    return ftp_download(argv[1]);
}