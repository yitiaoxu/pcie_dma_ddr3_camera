/**
 * PCIe DMA Benchmark Tool
 * Optimized version with enhanced readability and maintainability
 */

#include <stdio.h>
#include <stdint.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdlib.h>
#include <linux/input.h>
#include <errno.h>
#include <string.h>
#include <getopt.h>
#include <stdbool.h>
#include <libgen.h>
#include <sys/select.h>
#include <signal.h>
#include <sys/time.h>

#define DMA_DEVICE_PATH     "/dev/pcie_dma_memcpy"
#define VERSION_STRING      "2.0"
#define DEFAULT_TIMEOUT_MS  1000
#define BUFFER_ALIGNMENT    64
#define SAMPLE_BYTES        16
#define PROTOCOL_VERSION    "PHASE1_PROTO_V1"
#define ADDR_SEMANTICS      "BASE_PLUS_OFFSET"
#define MODE_PHASE1_1A      "phase1_1a"
#define FRAME_MAGIC         0xA5C39E7DU
#define FRAME_TAIL_MARKER   0x55AA11EEU
#define PIXFMT_GRAY8        1U
#define PIXFMT_RGB888       2U

/* IOCTL Command Codes */
enum DMA_COMMANDS {
    DMA_CMD_SETUP      = 0x01000000,
    DMA_CMD_START      = 0x02000000,
    DMA_CMD_GET_TIMING = 0x03000000,
    DMA_CMD_SHUTDOWN   = 0x04000000
};

typedef struct {
    uint32_t device_address;
    uint32_t transfer_size;
    uint32_t test_cycles;
    char input_device[64];
    bool single_frame_verify;
    uint32_t frame_id;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t frame_size_bytes;
    bool has_frame_header;
    uint32_t alignment_bytes;
    char pixel_format[16];
    char mode[16];
} AppConfig;

typedef struct {
    uint32_t src_phys_addr;
    uint32_t dst_phys_addr;
    uint32_t direction;
    uint32_t chunk_size;
    uint32_t total_size;
} DMAConfig;

typedef struct {
    float dma_read_rate;
    float dma_write_rate;
    float cpu_read_rate;
    float cpu_write_rate;
    uint32_t dma_read_time;
    uint32_t dma_write_time;
    uint32_t cpu_read_time;
    uint32_t cpu_write_time;
    uint32_t error_count;
} BenchmarkMetrics;

typedef struct {
    int dma_fd;
    int input_fd;
    void* mapped_memory;
    AppConfig config;
    BenchmarkMetrics metrics;
} DMAContext;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t protocol_version;
    uint32_t frame_id;
    uint32_t payload_len;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t pixel_format;
} FrameHeaderV1;

/* Global control flag */
volatile bool g_terminate = false;

static const char short_options[] = ":a:d:s:c:vh";
static const struct option long_options[] = {
    { "device",     required_argument,  NULL, 'd' },
    { "address",    required_argument,  NULL, 'a' },
    { "size",       required_argument,  NULL, 's' },
    { "cycles",     required_argument,  NULL, 'c' },
    { "single-frame-verify", no_argument, NULL, 1 },
    { "mode", required_argument, NULL, 10 },
    { "frame-id", required_argument, NULL, 2 },
    { "width", required_argument, NULL, 3 },
    { "height", required_argument, NULL, 4 },
    { "stride", required_argument, NULL, 5 },
    { "frame-size", required_argument, NULL, 6 },
    { "pixel-format", required_argument, NULL, 7 },
    { "has-frame-header", required_argument, NULL, 8 },
    { "alignment", required_argument, NULL, 9 },
    { "version",    no_argument,        NULL, 'v' },
    { "help",       no_argument,        NULL, 'h' },
    { NULL, 0, NULL, 0 }
};

/* Function prototypes */
static void show_usage(char **argv);
static bool parse_arguments(AppConfig *config, int argc, char **argv);
static void signal_handler(int signal);
static int initialize_dma(DMAContext *ctx);
static void cleanup_resources(DMAContext *ctx);
static int perform_write_test(DMAContext *ctx, uint16_t *write_buf);
static int perform_read_test(DMAContext *ctx, uint16_t *write_buf, uint16_t *read_buf);
static void aligned_memcpy(void* dest, void* src, size_t size);
static void execute_benchmark(DMAContext *ctx);
static uint32_t crc32_ieee(const uint8_t *data, size_t len);
static void bytes_to_hex(const uint8_t *src, size_t len, char *dst, size_t dst_size);
static void get_iso8601_timestamp(char *buf, size_t size);
static int perform_read_transfer(DMAContext *ctx, uint8_t *read_buf);
static uint32_t pixel_format_to_code(const char *pixel_format);
static int fill_test_frame(const AppConfig *cfg, uint8_t *frame, size_t frame_len, char *err, size_t err_size);
static int verify_target_block(const AppConfig *cfg, const uint8_t *buffer, size_t buffer_len,
                               bool *magic_check, bool *header_check, bool *tail_check);
static int validate_1b_image_protocol(const AppConfig *cfg, char *err, size_t err_size);
static int save_bmp_from_dma_buffer(const AppConfig *cfg, const uint8_t *buffer, const char *path);
static int run_1b_restore_and_log(DMAContext *ctx, const uint8_t *dma_result);
static int execute_single_frame_verify(DMAContext *ctx);

static void show_usage(char **argv) {
    fprintf(stdout,
        "PCIe DMA Benchmark Tool\n\n"
        "Usage: %s [options]\n\n"
        "Options:\n"
        " -a | --address        Target physical address (hex)\n"
        " -s | --size           Transfer size in bytes\n"
        " -c | --cycles         Test iterations\n"
        "      --single-frame-verify  Run 1A single-frame verification mode\n"
        "      --mode                Preset run mode (phase1_1a)\n"
        "      --frame-id            Frame ID for single-frame mode\n"
        "      --width               Image width for protocol freeze\n"
        "      --height              Image height for protocol freeze\n"
        "      --stride              Stride bytes for protocol freeze\n"
        "      --frame-size          Frame size bytes for protocol freeze\n"
        "      --pixel-format        Pixel format for protocol freeze\n"
        "      --has-frame-header    0 or 1 for protocol freeze\n"
        "      --alignment           Alignment bytes for protocol freeze\n"
        " -d | --device         Input device path\n"
        " -v | --version        Show version\n"
        " -h | --help           Show this help\n\n"
        "Example:\n"
        "  %s -a 0x01000000 -s 2048 -c 1000 -d /dev/input/event2\n"
        "  %s --mode phase1_1a -d /dev/input/event2 -a 0x01000000 -s 4096 --frame-id 1\n",
        basename(argv[0]), basename(argv[0]), basename(argv[0]));
}

static bool parse_arguments(AppConfig *config, int argc, char **argv) {
    memset(config, 0, sizeof(AppConfig));
    config->single_frame_verify = false;
    config->frame_id = 0;
    config->width = 0;
    config->height = 0;
    config->stride = 0;
    config->frame_size_bytes = 0;
    config->has_frame_header = false;
    config->alignment_bytes = BUFFER_ALIGNMENT;
    strncpy(config->pixel_format, "GRAY8", sizeof(config->pixel_format) - 1);
    strncpy(config->mode, "benchmark", sizeof(config->mode) - 1);
    int opt;

    while ((opt = getopt_long(argc, argv, short_options, long_options, NULL)) != -1) {
        switch (opt) {
        case 'a':
            config->device_address = strtoul(optarg, NULL, 16);
            break;
        case 's':
            config->transfer_size = atoi(optarg);
            break;
        case 'c':
            config->test_cycles = atoi(optarg);
            break;
        case 'd':
            strncpy(config->input_device, optarg, sizeof(config->input_device)-1);
            break;
        case 'v':
            printf("Version: %s\n", VERSION_STRING);
            exit(EXIT_SUCCESS);
        case 'h':
            show_usage(argv);
            exit(EXIT_SUCCESS);
        case 1:
            config->single_frame_verify = true;
            break;
        case 10:
            strncpy(config->mode, optarg, sizeof(config->mode) - 1);
            config->mode[sizeof(config->mode) - 1] = '\0';
            break;
        case 2:
            config->frame_id = strtoul(optarg, NULL, 10);
            break;
        case 3:
            config->width = strtoul(optarg, NULL, 10);
            break;
        case 4:
            config->height = strtoul(optarg, NULL, 10);
            break;
        case 5:
            config->stride = strtoul(optarg, NULL, 10);
            break;
        case 6:
            config->frame_size_bytes = strtoul(optarg, NULL, 10);
            break;
        case 7:
            strncpy(config->pixel_format, optarg, sizeof(config->pixel_format) - 1);
            config->pixel_format[sizeof(config->pixel_format) - 1] = '\0';
            break;
        case 8:
            config->has_frame_header = (atoi(optarg) != 0);
            break;
        case 9:
            config->alignment_bytes = strtoul(optarg, NULL, 10);
            break;
        default:
            fprintf(stderr, "Invalid option: -%c\n", optopt);
            return false;
        }
    }

    if (!config->device_address || !config->transfer_size || !strlen(config->input_device)) {
        fprintf(stderr, "Missing required parameters\n");
        return false;
    }

    if (strcmp(config->mode, MODE_PHASE1_1A) == 0) {
        const uint32_t min_frame_len = (uint32_t)(sizeof(FrameHeaderV1) + SAMPLE_BYTES + sizeof(uint32_t));
        config->single_frame_verify = true;
        if (!config->frame_size_bytes) {
            config->frame_size_bytes = config->transfer_size;
        }
        if (config->transfer_size < min_frame_len) {
            fprintf(stderr, "Protocol violation: len too small for framed test data\n");
            return false;
        }
        config->has_frame_header = true;
        uint32_t payload_len = config->transfer_size - (uint32_t)sizeof(FrameHeaderV1) - (uint32_t)sizeof(uint32_t);
        if (!config->stride) {
            config->stride = payload_len;
        }
        if (!config->width) {
            config->width = config->stride;
        }
        if (!config->height) {
            config->height = 1;
        }
        if (!strcmp(config->pixel_format, "GRAY8") || !strlen(config->pixel_format)) {
            strncpy(config->pixel_format, "GRAY8", sizeof(config->pixel_format) - 1);
            config->pixel_format[sizeof(config->pixel_format) - 1] = '\0';
        }
    } else if (strcmp(config->mode, "benchmark") != 0) {
        fprintf(stderr, "Unsupported mode: %s\n", config->mode);
        return false;
    }

    if (!config->single_frame_verify && !config->test_cycles) {
        fprintf(stderr, "Missing required parameter: --cycles for benchmark mode\n");
        return false;
    }

    if (config->single_frame_verify) {
        if (!config->frame_size_bytes) {
            config->frame_size_bytes = config->transfer_size;
        }
        if (config->frame_size_bytes != config->transfer_size) {
            fprintf(stderr, "Protocol violation: len must equal frame_size_bytes in 1A mode\n");
            return false;
        }
        if (!config->alignment_bytes || (config->device_address % config->alignment_bytes) ||
            (config->transfer_size % config->alignment_bytes)) {
            fprintf(stderr, "Protocol violation: address/len must satisfy alignment\n");
            return false;
        }
    }
    return true;
}

static void signal_handler(int signal) {
    g_terminate = true;
}

static int initialize_dma(DMAContext *ctx) {
    // Open DMA device
    if ((ctx->dma_fd = open(DMA_DEVICE_PATH, O_RDWR)) < 0) {
        perror("DMA device open failed");
        return -1;
    }

    // Open input device
    if ((ctx->input_fd = open(ctx->config.input_device, O_RDONLY | O_NONBLOCK)) < 0) {
        perror("Input device open failed");
        close(ctx->dma_fd);
        return -1;
    }

    printf("DMA and input devices opened successfully\n");
    return 0;
}

static void cleanup_resources(DMAContext *ctx) {
    if (ctx->mapped_memory) {
        munmap(ctx->mapped_memory, ctx->config.transfer_size);
    }
    if (ctx->dma_fd != -1) close(ctx->dma_fd);
    if (ctx->input_fd != -1) close(ctx->input_fd);
}

static void aligned_memcpy(void* dest, void* src, size_t size) {
    /* 64-byte aligned memory copy using NEON instructions */
    if (size & (BUFFER_ALIGNMENT-1)) {
        size = (size & -BUFFER_ALIGNMENT) + BUFFER_ALIGNMENT;
    }

    asm volatile (
        "sub %[dst], %[dst], #64 \n"
        "1: \n"
        "ldnp q0, q1, [%[src]] \n"
        "ldnp q2, q3, [%[src], #32] \n"
        "add %[dst], %[dst], #64 \n"
        "subs %[sz], %[sz], #64 \n"
        "add %[src], %[src], #64 \n"
        "stnp q0, q1, [%[dst]] \n"
        "stnp q2, q3, [%[dst], #32] \n"
        "b.gt 1b \n"
        : [dst]"+r"(dest), [src]"+r"(src), [sz]"+r"(size)
        : 
        : "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "cc", "memory");
}

static int perform_write_test(DMAContext *ctx, uint16_t *write_buf) {
    DMAConfig cfg = {
        .src_phys_addr = ctx->config.device_address,
        .total_size = ctx->config.transfer_size,
        .chunk_size = ctx->config.transfer_size,
        .direction = 0 // Write operation
    };

    // Setup DMA transfer
    uint32_t dev_addr = ioctl(ctx->dma_fd, DMA_CMD_SETUP, &cfg);
    if (!dev_addr) {
        fprintf(stderr, "DMA setup failed\n");
        return -1;
    }

    // Map memory for DMA
    ctx->mapped_memory = mmap(NULL, cfg.total_size, 
                            PROT_READ | PROT_WRITE, 
                            MAP_SHARED, ctx->dma_fd, 0);
    if (ctx->mapped_memory == MAP_FAILED) {
        perror("Memory mapping failed");
        return -1;
    }

    // Perform memory copy and measure time
    struct timeval start, end;
    gettimeofday(&start, NULL);
    aligned_memcpy(ctx->mapped_memory, write_buf, cfg.total_size);
    gettimeofday(&end, NULL);

    // Calculate metrics
    timersub(&end, &start, &end);
    ctx->metrics.cpu_write_time = end.tv_sec * 1000000 + end.tv_usec;
    ctx->metrics.cpu_write_rate = (cfg.total_size / (ctx->metrics.cpu_write_time / 1000000.0)) / (1024 * 1024);

    // Start DMA transfer
    if (ioctl(ctx->dma_fd, DMA_CMD_START, 0) < 0) {
        perror("DMA start failed");
        munmap(ctx->mapped_memory, cfg.total_size);
        return -1;
    }

    // Wait for completion
    fd_set fds;
    struct timeval timeout = { .tv_sec = 1 };
    FD_ZERO(&fds);
    FD_SET(ctx->input_fd, &fds);

    int ret = select(ctx->input_fd+1, &fds, NULL, NULL, &timeout);
    if (ret <= 0) {
        fprintf(stderr, "DMA write timeout\n");
        ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
        munmap(ctx->mapped_memory, cfg.total_size);
        return -1;
    }

    // Get DMA timing
    ctx->metrics.dma_write_time = ioctl(ctx->dma_fd, DMA_CMD_GET_TIMING, 0);
    ctx->metrics.dma_write_rate = (cfg.total_size / (ctx->metrics.dma_write_time / 1000000.0)) / (1024 * 1024);

    // Cleanup
    munmap(ctx->mapped_memory, cfg.total_size);
    return ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
}

static int perform_read_test(DMAContext *ctx, uint16_t *write_buf, uint16_t *read_buf) {
    DMAConfig cfg = {
        .src_phys_addr = ctx->config.device_address,
        .total_size = ctx->config.transfer_size,
        .chunk_size = ctx->config.transfer_size,
        .direction = 1 // Read operation
    };

    // Setup DMA transfer
    uint32_t dev_addr = ioctl(ctx->dma_fd, DMA_CMD_SETUP, &cfg);
    if (!dev_addr) {
        fprintf(stderr, "DMA setup failed\n");
        return -1;
    }

    // Start DMA transfer
    if (ioctl(ctx->dma_fd, DMA_CMD_START, 0) < 0) {
        perror("DMA start failed");
        return -1;
    }

    // Wait for completion
    fd_set fds;
    struct timeval timeout = { .tv_sec = 1 };
    FD_ZERO(&fds);
    FD_SET(ctx->input_fd, &fds);

    int ret = select(ctx->input_fd+1, &fds, NULL, NULL, &timeout);
    if (ret <= 0) {
        fprintf(stderr, "DMA read timeout\n");
        ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
        return -1;
    }

    // Map memory for access
    ctx->mapped_memory = mmap(NULL, cfg.total_size, 
                            PROT_READ | PROT_WRITE, 
                            MAP_SHARED, ctx->dma_fd, 0);
    if (ctx->mapped_memory == MAP_FAILED) {
        perror("Memory mapping failed");
        return -1;
    }

    // Perform memory copy and measure time
    struct timeval start, end;
    gettimeofday(&start, NULL);
    aligned_memcpy(read_buf, ctx->mapped_memory, cfg.total_size);
    gettimeofday(&end, NULL);

    // Calculate metrics
    timersub(&end, &start, &end);
    ctx->metrics.cpu_read_time = end.tv_sec * 1000000 + end.tv_usec;
    ctx->metrics.cpu_read_rate = (cfg.total_size / (ctx->metrics.cpu_read_time / 1000000.0)) / (1024 * 1024);

    // Verify data integrity
    for (int i = 0; i < cfg.total_size/2; i++) {
        if (read_buf[i] != write_buf[i]) {
            ctx->metrics.error_count++;
#ifdef DEBUG
            fprintf(stderr, "Data mismatch at %d: 0x%04X vs 0x%04X\n", 
                    i, write_buf[i], read_buf[i]);
#endif
        }
    }

    // Get DMA timing
    ctx->metrics.dma_read_time = ioctl(ctx->dma_fd, DMA_CMD_GET_TIMING, 0);
    ctx->metrics.dma_read_rate = (cfg.total_size / (ctx->metrics.dma_read_time / 1000000.0)) / (1024 * 1024);

    // Cleanup
    munmap(ctx->mapped_memory, cfg.total_size);
    return ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
}

static void execute_benchmark(DMAContext *ctx) {
    uint16_t *write_buffer = malloc(ctx->config.transfer_size);
    uint16_t *read_buffer = malloc(ctx->config.transfer_size);
    unsigned remaining = ctx->config.test_cycles;

    if (!write_buffer || !read_buffer) {
        perror("Memory allocation failed");
        goto cleanup;
    }

    // Initialize write buffer
    srand(time(NULL));
    for (int i = 0; i < ctx->config.transfer_size/2; i++) {
        write_buffer[i] = rand() % 0xFFFF;
    }

    BenchmarkMetrics totals = {0};
    unsigned completed = 0;

    while (remaining-- && !g_terminate) {
        memset(&ctx->metrics, 0, sizeof(BenchmarkMetrics));

        if (perform_write_test(ctx, write_buffer) < 0) {
            fprintf(stderr, "Write test failed\n");
            continue;
        }

        if (perform_read_test(ctx, write_buffer, read_buffer) < 0) {
            fprintf(stderr, "Read test failed\n");
            continue;
        }

        // Accumulate metrics
        completed++;
        totals.dma_write_time += ctx->metrics.dma_write_time;
        totals.dma_read_time += ctx->metrics.dma_read_time;
        totals.cpu_write_time += ctx->metrics.cpu_write_time;
        totals.cpu_read_time += ctx->metrics.cpu_read_time;
        totals.dma_write_rate += ctx->metrics.dma_write_rate;
        totals.dma_read_rate += ctx->metrics.dma_read_rate;
        totals.cpu_write_rate += ctx->metrics.cpu_write_rate;
        totals.cpu_read_rate += ctx->metrics.cpu_read_rate;
        totals.error_count += ctx->metrics.error_count;

        // Display progress
        printf("\rCompleted: %u/%u cycles | Errors: %u", 
              completed, ctx->config.test_cycles, totals.error_count);
        fflush(stdout);
    }

    // Print final report
    printf("\n\nFinal Report:\n");
    printf("DMA Write: %.2f MB/s (avg)\n", totals.dma_write_rate / completed);
    printf("DMA Read:  %.2f MB/s (avg)\n", totals.dma_read_rate / completed);
    printf("CPU Write: %.2f MB/s (avg)\n", totals.cpu_write_rate / completed);
    printf("CPU Read:  %.2f MB/s (avg)\n", totals.cpu_read_rate / completed);
    printf("Total errors: %u\n", totals.error_count);

cleanup:
    free(write_buffer);
    free(read_buffer);
}

static uint32_t crc32_ieee(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
        }
    }
    return ~crc;
}

static void bytes_to_hex(const uint8_t *src, size_t len, char *dst, size_t dst_size) {
    size_t required = len * 2 + 1;
    if (dst_size < required) {
        if (dst_size > 0) {
            dst[0] = '\0';
        }
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        snprintf(dst + (i * 2), 3, "%02x", src[i]);
    }
    dst[len * 2] = '\0';
}

static void get_iso8601_timestamp(char *buf, size_t size) {
    struct timeval tv;
    struct tm tm_now;
    gettimeofday(&tv, NULL);
    localtime_r(&tv.tv_sec, &tm_now);
    strftime(buf, size, "%Y-%m-%dT%H:%M:%S%z", &tm_now);
}

static uint32_t pixel_format_to_code(const char *pixel_format) {
    if (!strcmp(pixel_format, "GRAY8")) {
        return PIXFMT_GRAY8;
    }
    if (!strcmp(pixel_format, "RGB888")) {
        return PIXFMT_RGB888;
    }
    return 0U;
}

static int fill_test_frame(const AppConfig *cfg, uint8_t *frame, size_t frame_len, char *err, size_t err_size) {
    const size_t header_size = sizeof(FrameHeaderV1);
    const size_t tail_size = sizeof(uint32_t);
    if (frame_len < header_size + SAMPLE_BYTES + tail_size) {
        snprintf(err, err_size, "frame_len too small for header/signature/tail");
        return -1;
    }
    if (cfg->has_frame_header != true) {
        snprintf(err, err_size, "has_frame_header must be 1 for target block confirm");
        return -1;
    }

    const uint32_t pixel_code = pixel_format_to_code(cfg->pixel_format);
    if (!pixel_code) {
        snprintf(err, err_size, "unsupported pixel_format: %s", cfg->pixel_format);
        return -1;
    }

    const uint32_t payload_len = (uint32_t)(frame_len - header_size - tail_size);
    FrameHeaderV1 header = {
        .magic = FRAME_MAGIC,
        .protocol_version = 1U,
        .frame_id = cfg->frame_id,
        .payload_len = payload_len,
        .width = cfg->width,
        .height = cfg->height,
        .stride = cfg->stride,
        .pixel_format = pixel_code
    };
    memcpy(frame, &header, header_size);

    uint8_t *payload = frame + header_size;
    const uint8_t fixed_signature[SAMPLE_BYTES] = {
        0x46, 0x52, 0x4D, 0x53, 0x49, 0x47, 0x5F, 0x56,
        0x31, 0x5F, 0x48, 0x45, 0x41, 0x44, 0x10, 0x7E
    };
    memcpy(payload, fixed_signature, SAMPLE_BYTES);
    for (uint32_t i = SAMPLE_BYTES; i < payload_len; ++i) {
        payload[i] = (uint8_t)(i & 0xFF);
    }

    uint32_t tail = FRAME_TAIL_MARKER;
    memcpy(frame + header_size + payload_len, &tail, tail_size);
    return 0;
}

static int verify_target_block(const AppConfig *cfg, const uint8_t *buffer, size_t buffer_len,
                               bool *magic_check, bool *header_check, bool *tail_check) {
    const size_t header_size = sizeof(FrameHeaderV1);
    const size_t tail_size = sizeof(uint32_t);
    const size_t min_len = header_size + SAMPLE_BYTES + tail_size;
    if (buffer_len < min_len) {
        *magic_check = false;
        *header_check = false;
        *tail_check = false;
        return -1;
    }

    FrameHeaderV1 hdr;
    memcpy(&hdr, buffer, sizeof(hdr));
    const uint32_t expected_payload = (uint32_t)(buffer_len - header_size - tail_size);
    const uint32_t expected_pix = pixel_format_to_code(cfg->pixel_format);
    *magic_check = (hdr.magic == FRAME_MAGIC);
    *header_check =
        (hdr.protocol_version == 1U) &&
        (hdr.frame_id == cfg->frame_id) &&
        (hdr.payload_len == expected_payload) &&
        (hdr.width == cfg->width) &&
        (hdr.height == cfg->height) &&
        (hdr.stride == cfg->stride) &&
        (hdr.pixel_format == expected_pix);

    const uint8_t expected_signature[SAMPLE_BYTES] = {
        0x46, 0x52, 0x4D, 0x53, 0x49, 0x47, 0x5F, 0x56,
        0x31, 0x5F, 0x48, 0x45, 0x41, 0x44, 0x10, 0x7E
    };
    bool signature_check = (memcmp(buffer + header_size, expected_signature, SAMPLE_BYTES) == 0);

    uint32_t tail = 0U;
    memcpy(&tail, buffer + buffer_len - tail_size, tail_size);
    *tail_check = (tail == FRAME_TAIL_MARKER) && signature_check;

    return 0;
}

static int perform_read_transfer(DMAContext *ctx, uint8_t *read_buf) {
    DMAConfig cfg = {
        .src_phys_addr = ctx->config.device_address,
        .total_size = ctx->config.transfer_size,
        .chunk_size = ctx->config.transfer_size,
        .direction = 1
    };

    uint32_t dev_addr = ioctl(ctx->dma_fd, DMA_CMD_SETUP, &cfg);
    if (!dev_addr) {
        fprintf(stderr, "DMA setup failed\n");
        return -1;
    }

    if (ioctl(ctx->dma_fd, DMA_CMD_START, 0) < 0) {
        perror("DMA start failed");
        return -1;
    }

    fd_set fds;
    struct timeval timeout = { .tv_sec = 1 };
    FD_ZERO(&fds);
    FD_SET(ctx->input_fd, &fds);
    int ret = select(ctx->input_fd + 1, &fds, NULL, NULL, &timeout);
    if (ret <= 0) {
        fprintf(stderr, "DMA read timeout\n");
        ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
        return -1;
    }

    ctx->mapped_memory = mmap(NULL, cfg.total_size,
                              PROT_READ | PROT_WRITE,
                              MAP_SHARED, ctx->dma_fd, 0);
    if (ctx->mapped_memory == MAP_FAILED) {
        perror("Memory mapping failed");
        return -1;
    }

    aligned_memcpy(read_buf, ctx->mapped_memory, cfg.total_size);
    munmap(ctx->mapped_memory, cfg.total_size);
    ctx->mapped_memory = NULL;

    return ioctl(ctx->dma_fd, DMA_CMD_SHUTDOWN, 0);
}

static int validate_1b_image_protocol(const AppConfig *cfg, char *err, size_t err_size) {
    const uint32_t bytes_per_pixel =
        (!strcmp(cfg->pixel_format, "GRAY8")) ? 1U :
        (!strcmp(cfg->pixel_format, "RGB888")) ? 3U : 0U;

    if (!bytes_per_pixel) {
        snprintf(err, err_size, "unsupported pixel_format: %s", cfg->pixel_format);
        return -1;
    }
    if (!cfg->width || !cfg->height) {
        snprintf(err, err_size, "width/height must be non-zero");
        return -1;
    }
    if (cfg->has_frame_header) {
        snprintf(err, err_size, "has_frame_header=1 is not supported in PHASE1_PROTO_V1");
        return -1;
    }
    const uint64_t row_bytes = (uint64_t)cfg->width * bytes_per_pixel;
    if (cfg->stride < row_bytes) {
        snprintf(err, err_size, "stride(%u) < row_bytes(%llu)", cfg->stride,
                 (unsigned long long)row_bytes);
        return -1;
    }
    const uint64_t image_bytes = (uint64_t)cfg->stride * cfg->height;
    if (cfg->transfer_size != cfg->frame_size_bytes) {
        snprintf(err, err_size, "len must equal frame_size_bytes");
        return -1;
    }
    if (cfg->transfer_size != image_bytes) {
        snprintf(err, err_size, "len(%u) != image_bytes(%llu)", cfg->transfer_size,
                 (unsigned long long)image_bytes);
        return -1;
    }
    return 0;
}

static int save_bmp_from_dma_buffer(const AppConfig *cfg, const uint8_t *buffer, const char *path) {
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        perror("Open output image failed");
        return -1;
    }

    const uint32_t width = cfg->width;
    const uint32_t height = cfg->height;
    const bool is_gray = (!strcmp(cfg->pixel_format, "GRAY8"));
    const uint32_t src_bpp = is_gray ? 1U : 3U;
    const uint32_t dst_row_bytes = width * 3U;
    const uint32_t bmp_row_stride = (dst_row_bytes + 3U) & ~3U;
    const uint32_t pixel_data_size = bmp_row_stride * height;
    const uint32_t file_size = 54U + pixel_data_size;

    uint8_t file_header[14] = {0};
    uint8_t info_header[40] = {0};

    file_header[0] = 'B';
    file_header[1] = 'M';
    file_header[2] = (uint8_t)(file_size & 0xFF);
    file_header[3] = (uint8_t)((file_size >> 8) & 0xFF);
    file_header[4] = (uint8_t)((file_size >> 16) & 0xFF);
    file_header[5] = (uint8_t)((file_size >> 24) & 0xFF);
    file_header[10] = 54;

    info_header[0] = 40;
    info_header[4] = (uint8_t)(width & 0xFF);
    info_header[5] = (uint8_t)((width >> 8) & 0xFF);
    info_header[6] = (uint8_t)((width >> 16) & 0xFF);
    info_header[7] = (uint8_t)((width >> 24) & 0xFF);
    info_header[8] = (uint8_t)(height & 0xFF);
    info_header[9] = (uint8_t)((height >> 8) & 0xFF);
    info_header[10] = (uint8_t)((height >> 16) & 0xFF);
    info_header[11] = (uint8_t)((height >> 24) & 0xFF);
    info_header[12] = 1;
    info_header[14] = 24;
    info_header[20] = (uint8_t)(pixel_data_size & 0xFF);
    info_header[21] = (uint8_t)((pixel_data_size >> 8) & 0xFF);
    info_header[22] = (uint8_t)((pixel_data_size >> 16) & 0xFF);
    info_header[23] = (uint8_t)((pixel_data_size >> 24) & 0xFF);

    if (fwrite(file_header, 1, sizeof(file_header), fp) != sizeof(file_header) ||
        fwrite(info_header, 1, sizeof(info_header), fp) != sizeof(info_header)) {
        fclose(fp);
        return -1;
    }

    uint8_t *row = calloc(1, bmp_row_stride);
    if (!row) {
        fclose(fp);
        perror("Allocate bmp row buffer failed");
        return -1;
    }

    for (uint32_t y = 0; y < height; ++y) {
        const uint32_t src_y = height - 1U - y;
        const uint8_t *src = buffer + (uint64_t)src_y * cfg->stride;
        for (uint32_t x = 0; x < width; ++x) {
            if (is_gray) {
                const uint8_t v = src[x];
                row[x * 3 + 0] = v;
                row[x * 3 + 1] = v;
                row[x * 3 + 2] = v;
            } else {
                const uint8_t r = src[x * src_bpp + 0];
                const uint8_t g = src[x * src_bpp + 1];
                const uint8_t b = src[x * src_bpp + 2];
                row[x * 3 + 0] = b;
                row[x * 3 + 1] = g;
                row[x * 3 + 2] = r;
            }
        }
        if (fwrite(row, 1, bmp_row_stride, fp) != bmp_row_stride) {
            free(row);
            fclose(fp);
            return -1;
        }
    }

    free(row);
    fclose(fp);
    return 0;
}

static int run_1b_restore_and_log(DMAContext *ctx, const uint8_t *dma_result) {
    char err[160] = {0};
    if (validate_1b_image_protocol(&ctx->config, err, sizeof(err)) != 0) {
        fprintf(stderr, "1B protocol check failed: %s\n", err);
        return -1;
    }

    char output_path[160];
    snprintf(output_path, sizeof(output_path), "phase1_1b_frame_%u.bmp", ctx->config.frame_id);
    if (save_bmp_from_dma_buffer(&ctx->config, dma_result, output_path) != 0) {
        fprintf(stderr, "1B image restore failed: output=%s\n", output_path);
        return -1;
    }

    char timestamp[40];
    get_iso8601_timestamp(timestamp, sizeof(timestamp));
    printf("{\"frame_id\":%u,\"ddr_addr\":\"0x%08X\",\"len\":%u,\"width\":%u,\"height\":%u,"
           "\"stride\":%u,\"pixel_format\":\"%s\",\"output_path\":\"%s\","
           "\"timestamp\":\"%s\",\"result\":\"PASS\"}\n",
           ctx->config.frame_id, ctx->config.device_address, ctx->config.transfer_size,
           ctx->config.width, ctx->config.height, ctx->config.stride, ctx->config.pixel_format,
           output_path, timestamp);
    return 0;
}

static int execute_single_frame_verify(DMAContext *ctx) {
    uint8_t *ground_truth = malloc(ctx->config.transfer_size);
    uint8_t *dma_result = malloc(ctx->config.transfer_size);
    if (!ground_truth || !dma_result) {
        perror("Memory allocation failed");
        free(ground_truth);
        free(dma_result);
        return -1;
    }

    /* Ground truth source is fixed: ARM pre-write copy */
    char build_err[160] = {0};
    if (fill_test_frame(&ctx->config, ground_truth, ctx->config.transfer_size, build_err, sizeof(build_err)) != 0) {
        fprintf(stderr, "Single-frame verify: frame build failed (%s)\n", build_err);
        free(ground_truth);
        free(dma_result);
        return -1;
    }

    if (perform_write_test(ctx, (uint16_t *)ground_truth) < 0) {
        fprintf(stderr, "Single-frame verify: write stage failed\n");
        free(ground_truth);
        free(dma_result);
        return -1;
    }

    if (perform_read_transfer(ctx, dma_result) < 0) {
        fprintf(stderr, "Single-frame verify: read stage failed\n");
        free(ground_truth);
        free(dma_result);
        return -1;
    }

    uint32_t crc_gt = crc32_ieee(ground_truth, ctx->config.transfer_size);
    uint32_t crc_dma = crc32_ieee(dma_result, ctx->config.transfer_size);

    char first16_hex[SAMPLE_BYTES * 2 + 1];
    char last16_hex[SAMPLE_BYTES * 2 + 1];
    const size_t sample_len = (ctx->config.transfer_size < SAMPLE_BYTES) ?
                              ctx->config.transfer_size : SAMPLE_BYTES;
    bytes_to_hex(dma_result, sample_len, first16_hex, sizeof(first16_hex));
    bytes_to_hex(dma_result + (ctx->config.transfer_size - sample_len), sample_len,
                 last16_hex, sizeof(last16_hex));

    char timestamp[40];
    get_iso8601_timestamp(timestamp, sizeof(timestamp));

    bool magic_check = false;
    bool header_check = false;
    bool tail_check = false;
    if (verify_target_block(&ctx->config, dma_result, ctx->config.transfer_size,
                            &magic_check, &header_check, &tail_check) != 0) {
        magic_check = false;
        header_check = false;
        tail_check = false;
    }

    bool pass = magic_check && header_check && tail_check && (crc_gt == crc_dma);
    if (!pass) {
        ctx->metrics.error_count++;
    }

    printf("{\"protocol_version\":\"%s\",\"frame_id\":%u,\"ddr_addr\":\"0x%08X\",\"len\":%u,"
           "\"crc_gt\":\"0x%08X\",\"crc_dma\":\"0x%08X\",\"first16\":\"%s\",\"last16\":\"%s\","
           "\"timestamp\":\"%s\",\"result\":\"%s\",\"magic_check\":%s,"
           "\"header_check\":%s,\"tail_check\":%s,\"error_count_total\":%u}\n",
           PROTOCOL_VERSION, ctx->config.frame_id, ctx->config.device_address,
           ctx->config.transfer_size, crc_gt, crc_dma, first16_hex, last16_hex,
           timestamp, pass ? "PASS" : "FAIL",
           magic_check ? "true" : "false",
           header_check ? "true" : "false",
           tail_check ? "true" : "false",
           ctx->metrics.error_count);

    printf("ProtocolFreeze: ground_truth=ARM_PREWRITE_COPY, checksum=CRC32, "
           "addr_semantics=%s, pixel_format=%s, width=%u, height=%u, stride=%u, "
           "frame_size_bytes=%u, has_frame_header=%u, alignment_bytes=%u\n",
           ADDR_SEMANTICS, ctx->config.pixel_format, ctx->config.width, ctx->config.height,
           ctx->config.stride, ctx->config.frame_size_bytes, ctx->config.has_frame_header ? 1 : 0,
           ctx->config.alignment_bytes);

    if (!pass) {
        size_t mismatch_idx = 0;
        bool found = false;
        for (mismatch_idx = 0; mismatch_idx < ctx->config.transfer_size; ++mismatch_idx) {
            if (ground_truth[mismatch_idx] != dma_result[mismatch_idx]) {
                found = true;
                break;
            }
        }
        if (found) {
            fprintf(stderr,
                    "Mismatch detail: frame_id=%u first_mismatch_offset=%zu gt=0x%02X dma=0x%02X\n",
                    ctx->config.frame_id, mismatch_idx, ground_truth[mismatch_idx], dma_result[mismatch_idx]);
        }
    }

    free(ground_truth);
    free(dma_result);
    return pass ? 0 : 1;
}

int main(int argc, char *argv[]) {
    AppConfig config;
    DMAContext ctx = {0};

    if (!parse_arguments(&config, argc, argv)) {
        show_usage(argv);
        exit(EXIT_FAILURE);
    }

    signal(SIGINT, signal_handler);
    ctx.config = config;

    if (initialize_dma(&ctx) < 0) {
        exit(EXIT_FAILURE);
    }

    if (ctx.config.single_frame_verify) {
        int ret = execute_single_frame_verify(&ctx);
        cleanup_resources(&ctx);
        return (ret == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    execute_benchmark(&ctx);
    cleanup_resources(&ctx);

    return EXIT_SUCCESS;
}