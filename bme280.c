#include "bme280.h"
#include <fcntl.h>
#include <i2c/smbus.h>
#include <linux/i2c-dev.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include "compensation.h"
#include <sys/mman.h>
#include <errno.h>

FILE *logFile = NULL;
static pthread_mutex_t logMutex = PTHREAD_MUTEX_INITIALIZER;

void init_log(const char *filename) {
    logFile = fopen(filename, "a");
    if (!logFile) {
        printf("Error al abrir archivo de log: %s\n", filename);
        pthread_mutex_destroy(&logMutex);
        exit(EXIT_FAILURE);
    }
}

void log_write(const char *message) {
    if (!logFile) return;
    pthread_mutex_lock(&logMutex);
    if (logFile) {
        fputs(message, logFile);
        fflush(logFile);
    }
    pthread_mutex_unlock(&logMutex);
}

void close_log() {
    if (logFile) {
        fclose(logFile);
        logFile = NULL;
    }
    pthread_mutex_destroy(&logMutex);
}

#pragma pack(push, 1)
typedef struct {
    uint32_t last_update;
    uint16_t temperature;
    uint32_t pressure;
    uint8_t humidity;
    uint8_t valid;
} sensor_data_t;
#pragma pack(pop)

#define SHM_PATH "/dev/shm/bme280_data.bin"

sensor_data_t* init_shared_memory_blocking() {
    int fd;
    sensor_data_t *shm;

    fd = open(SHM_PATH, O_RDWR | O_CREAT | O_EXCL, 0666);
    if (fd < 0) {
        if (errno == EEXIST) {
            printf("⚠️ Memoria compartida ya existe. Abriendo...\n");
            fd = open(SHM_PATH, O_RDWR);
            if (fd < 0) {
                perror("Error abriendo memoria existente");
                return NULL;
            }
        } else {
            perror("Error creando memoria compartida");
            return NULL;
        }
    }

    if (lseek(fd, 0, SEEK_END) == 0) {
        if (ftruncate(fd, sizeof(sensor_data_t)) < 0) {
            perror("Error truncando archivo");
            close(fd);
            return NULL;
        }
    }

    shm = mmap(NULL, sizeof(sensor_data_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);

    if (shm == MAP_FAILED) {
        perror("Error mapeando memoria");
        return NULL;
    }

    return shm;
}

static inline uint32_t timestamp_to_custom(uint64_t time) {
    struct tm t = {0};
    t.tm_year = 2020 - 1900;
    t.tm_mon = 0;
    t.tm_mday = 1;
    t.tm_hour = 0;
    t.tm_min = 0;
    t.tm_sec = 0;
    t.tm_isdst = 0;

    uint64_t epoch2020 = (uint64_t)timegm(&t);
    return (uint32_t)(time - epoch2020);
}

void update_sensor_data_blocking(sensor_data_t *shm, double temp, double pres, double hum) {
    // temperature
    if (temp < -327.68) temp = -327.68;
    if (temp > 327.67) temp = 327.67;
    shm->temperature = (uint16_t)llround(temp * 100.0);

    // pressure
    if (pres < 0) pres = 0;
    shm->pressure = (uint32_t)llround(pres);

    // humiiiidity
    if (hum < 0.0) hum = 0.0;
    if (hum > 100.0) hum = 100.0;
    shm->humidity = (uint8_t)llround(hum);

    // timestamp
    uint64_t now = time(NULL);
    shm->last_update = timestamp_to_custom(now);

    shm->valid = 1;

    msync(shm, sizeof(sensor_data_t), MS_SYNC);

    // log
    char msg_buffer[100];
    snprintf(msg_buffer, sizeof(msg_buffer), "%ld,%.2f,%.2f,%.2f\n",
             now, temp, pres, hum);
    log_write(msg_buffer);

    printf("Sensor real: T=%.2f°C P=%.2fhPa H=%.2f%%\n", temp, pres, hum);
}

int fd = 0;
sensor_data_t *shm;

void handle_sigint(int sig) {
    if (fd > 0) {
        close(fd);
        printf("\nBye...\n");
    }
    munmap(shm, sizeof(sensor_data_t));
    unlink(SHM_PATH);
    exit(0);
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        printf("Must be one arguments\n");
        return 1;
    }

    init_log(argv[1]);
    signal(SIGINT, handle_sigint);

    uint8_t dataBlock[8];
    int32_t temp_int = 0, press_int = 0, hum_int = 0;
    double station_press = 0.0, station_temp = 0.0, station_rh = 0.0;

    shm = init_shared_memory_blocking();
    if (!shm) {
        fprintf(stderr, "Error initializing shared memory\n");
        return 1;
    }

    shm->valid = 0;
    msync(shm, sizeof(sensor_data_t), MS_SYNC);

    if ((fd = open(DEV_PATH, O_RDWR)) < 0) {
        perror("Unable to open i2c device");
        return 1;
    }

    /* configure i2c slave */
    if (ioctl(fd, I2C_SLAVE, DEV_ID) < 0) {
        perror("Unable to configure i2c slave device");
        close(fd);
        return 2;
    }

    /* check our identification */
    if (i2c_smbus_read_byte_data(fd, IDENT) != 0x60) {
        perror("device ident error");
        close(fd);
        return 3;
    }

    /* device soft reset */
    i2c_smbus_write_byte_data(fd, SOFT_RESET, 0xB6);
    usleep(50000);

    /* read and set compensation parameters */
    setCompensationParams(fd);

    /* humidity o/s x 1 */
    i2c_smbus_write_byte_data(fd, CTRL_HUM, 0x1);

    /* filter off */
    i2c_smbus_write_byte_data(fd, CONFIG, 0);

    /* set forced mode, pres o/s x 1, temp o/s x 1 and take 1st reading */
    i2c_smbus_write_byte_data(fd, CTRL_MEAS, 0x25);

    for (;;) {
        /* Sleep for 5 seconds for demonstration purposes.
         * Data can be streamed with a sleep time down to 10 ms [usleep(10000)]
         * with oversampling set at x1.
         */
        sleep(5);

        /* check data is ready to read */
        if ((i2c_smbus_read_byte_data(fd, STATUS) & 0x9) != 0) {
            printf("%s\n", "Error, data not ready");
            continue;
        }

        /* read data registers */
        i2c_smbus_read_i2c_block_data(fd, DATA_START_ADDR, DATA_LENGTH, dataBlock);

        /* awake and take next reading */
        i2c_smbus_write_byte_data(fd, CTRL_MEAS, 0x25);

        /* get raw temp */
        temp_int = (dataBlock[3] << 16 | dataBlock[4] << 8 | dataBlock[5]) >> 4;

        /* get raw pressure */
        press_int = (dataBlock[0] << 16 | dataBlock[1] << 8 | dataBlock[2]) >> 4;

        /* get raw humidity */
        hum_int = dataBlock[6] << 8 | dataBlock[7];

        /* calculate and print compensated values */
        station_temp = BME280_compensate_T_double(temp_int);
        station_press = BME280_compensate_P_double(press_int) / 100.0;
        station_rh = BME280_compensate_H_double(hum_int);

        update_sensor_data_blocking(shm, station_temp, station_press, station_rh);
    }

    return 0;
}

