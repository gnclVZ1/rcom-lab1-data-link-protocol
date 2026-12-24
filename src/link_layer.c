// rcom 2026 2027
// link layer protocol

#include "link_layer.h"
#include "serial_port.h"

#include <stdio.h>
#include <unistd.h>
#include <signal.h>
#include <string.h>
#include <time.h>
#include <errno.h>

#define _POSIX_SOURCE 1

// flag and escape bytes used for the byte stuffing
#define FLAG         0x7E
#define ESC          0x7D
#define MOD_ESC      0x20

// address field tells who sent the command
#define ADDR_TX_CMD  0x03 // commands from tx and replies from rx
#define ADDR_RX_CMD  0x01 // commands from rx and replies from tx

// control field values for each frame
#define CTRL_SET     0x03
#define CTRL_UA      0x07
#define CTRL_DISC    0x0B
#define CTRL_RR0     0xAA
#define CTRL_RR1     0xAB
#define CTRL_REJ0    0x54
#define CTRL_REJ1    0x55

#define CTRL_I0      0x00
#define CTRL_I1      0x80

// states of the state machine that reads frames byte by byte
// start flag a c bcc1 data and stop
typedef enum {
    STATE_START,
    STATE_FLAG_RCV,
    STATE_A_RCV,
    STATE_C_RCV,
    STATE_BCC1_OK,
    STATE_READ_DATA,
    STATE_STOP
} LinkState;

// globals shared by the functions
static LinkLayer connectionParams;
static unsigned char txSequence = 0; // number of the next i frame to send 0 or 1
static unsigned char rxExpected = 0; // number of the i frame the receiver is waiting for

static volatile int alarmTriggered = FALSE;
static volatile int alarmCount = 0;
static int linkLost = FALSE; // rx sets this when nothing arrives for too long so tx gave up

// counters for the statistics printed in llclose
typedef struct {
    unsigned long totalFramesSent;
    unsigned long totalIFrameRetries;
    unsigned long totalTimeouts;
    unsigned long totalREJReceived;
    unsigned long totalDataBytes;
    struct timespec startTime; // when the connection was opened
    struct timespec endTime;   // when llclose started
} ProtocolStats;

static ProtocolStats stats;

// the alarm only sets a flag and the loops do the retransmission
static void sigAlarmHandler(int signal)
{
    alarmTriggered = TRUE;
    alarmCount++;
    stats.totalTimeouts++;
}

// installs the alarm handler
static void setupAlarm()
{
    struct sigaction act = {0};
    act.sa_handler = &sigAlarmHandler;
    sigemptyset(&act.sa_mask);
    act.sa_flags = 0;
    sigaction(SIGALRM, &act, NULL);
}

// prints the statistics and the efficiency
static void printStatistics(const char *role)
{
    double totalTime = (stats.endTime.tv_sec - stats.startTime.tv_sec)
                     + (stats.endTime.tv_nsec - stats.startTime.tv_nsec) / 1e9;
    printf("\n==================================================\n");
    printf("         LINK LAYER PROTOCOL STATISTICS (%s)      \n", role);
    printf("==================================================\n");
    printf(" Total Execution Time      : %.2f seconds\n", totalTime);
    printf(" User Data Transferred     : %lu bytes\n", stats.totalDataBytes);
    if (strcmp(role, "Tx") == 0) {
        printf(" Total Frames Sent         : %lu\n", stats.totalFramesSent);
        printf(" Timeouts Experienced      : %lu\n", stats.totalTimeouts);
        printf(" REJ Frames Received       : %lu\n", stats.totalREJReceived);
        printf(" I-Frame Retransmissions   : %lu\n", stats.totalIFrameRetries);
    }
    if (totalTime > 0) {
        double byteRate = stats.totalDataBytes / totalTime;
        printf(" Practical Bitrate (R)     : %.2f bps\n", byteRate * 8);
        printf(" Protocol Efficiency (S)   : %.4f (R / %d)\n", 
               (byteRate * 8) / connectionParams.baudRate, connectionParams.baudRate);
    }
    printf("==================================================\n\n");
}

////////////////////////////////////////////////
// LLOPEN
////////////////////////////////////////////////
int llOpenTx(LinkLayer llParameters)
{
    // reset the stats and open the serial port
    connectionParams = llParameters;
    memset(&stats, 0, sizeof(stats));

    if (openSerialPort(connectionParams.serialPort, connectionParams.baudRate) < 0) {
        perror("openSerialPort");
        return -1;
    }

    setupAlarm();

    // set frame flag a c bcc1 flag
    unsigned char setFrame[5] = {
        FLAG, 
        ADDR_TX_CMD, 
        CTRL_SET, 
        ADDR_TX_CMD ^ CTRL_SET, 
        FLAG
    };

    LinkState state = STATE_START;
    unsigned char byte;
    alarmCount = 0;
    alarmTriggered = FALSE;

    // send set and wait for ua and resend after each timeout
    while (state != STATE_STOP && alarmCount <= connectionParams.nRetransmissions)
    {
        if (alarmTriggered == FALSE && alarmCount == 0 && state == STATE_START) {
            // first time sending
            writeBytesSerialPort(setFrame, 5);
            stats.totalFramesSent++;
            alarm(connectionParams.timeout);
        }
        else if (alarmTriggered == TRUE) {
            // timeout so send it again
            printf("[Tx llopen] Timeout occurred. Resending SET (retry %d/%d)...\n", 
                   alarmCount, connectionParams.nRetransmissions);
            writeBytesSerialPort(setFrame, 5);
            stats.totalFramesSent++;
            alarmTriggered = FALSE;
            state = STATE_START;
            alarm(connectionParams.timeout);
        }

        int res = readByteSerialPort(&byte);
        if (res <= 0) continue;

        // state machine to check the ua byte by byte
        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;
            case STATE_FLAG_RCV:
                if (byte == ADDR_TX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;
            case STATE_A_RCV:
                if (byte == CTRL_UA) state = STATE_C_RCV;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_C_RCV:
                if (byte == (ADDR_TX_CMD ^ CTRL_UA)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_BCC1_OK:
                if (byte == FLAG) state = STATE_STOP;
                else state = STATE_START;
                break;
            default:
                break;
        }
    }

    alarm(0); // turn off the alarm

    if (state != STATE_STOP) {
        fprintf(stderr, "[Tx llopen] Failed to receive UA after %d retries.\n", connectionParams.nRetransmissions);
        return -1;
    }

    txSequence = 0;
    clock_gettime(CLOCK_MONOTONIC, &stats.startTime); // start counting the time here
    printf("[Tx llopen] Connection established successfully.\n");
    return 0;
}

int llOpenRx(LinkLayer llParameters)
{
    // wait for the set from the transmitter
    connectionParams = llParameters;
    memset(&stats, 0, sizeof(stats));

    if (openSerialPort(connectionParams.serialPort, connectionParams.baudRate) < 0) {
        perror("openSerialPort");
        return -1;
    }

    // rx also needs the alarm so it doesnt get stuck if tx gives up
    setupAlarm();

    LinkState state = STATE_START;
    unsigned char byte;

    // only accept a valid set
    while (state != STATE_STOP) {
        if (readByteSerialPort(&byte) <= 0) continue;

        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;
            case STATE_FLAG_RCV:
                if (byte == ADDR_TX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;
            case STATE_A_RCV:
                if (byte == CTRL_SET) state = STATE_C_RCV;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_C_RCV:
                if (byte == (ADDR_TX_CMD ^ CTRL_SET)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_BCC1_OK:
                if (byte == FLAG) state = STATE_STOP;
                else state = STATE_START;
                break;
            default:
                break;
        }
    }

    // send ua back with address 0x03
    unsigned char uaFrame[5] = {
        FLAG, 
        ADDR_TX_CMD, 
        CTRL_UA, 
        ADDR_TX_CMD ^ CTRL_UA, 
        FLAG
    };

    writeBytesSerialPort(uaFrame, 5);
    rxExpected = 0;
    clock_gettime(CLOCK_MONOTONIC, &stats.startTime); // start counting the time here
    printf("[Rx llopen] SET received, UA sent. Connection opened.\n");
    return 0;
}

////////////////////////////////////////////////
// LLSEND
////////////////////////////////////////////////
int llSend(const unsigned char *buf, int bufSize)
{
    // worst case every byte gets stuffed so the frame can double
    if (bufSize > MAX_PAYLOAD_SIZE || bufSize <= 0) return -1;

    unsigned char ctrlField = (txSequence == 0) ? CTRL_I0 : CTRL_I1;
    unsigned char expectedRR = (txSequence == 0) ? CTRL_RR1 : CTRL_RR0;
    unsigned char currentREJ = (txSequence == 0) ? CTRL_REJ0 : CTRL_REJ1;
    unsigned char previousRR = (txSequence == 0) ? CTRL_RR0 : CTRL_RR1;

    // bcc2 is the xor of all the data before stuffing
    unsigned char bcc2 = 0x00;
    for (int i = 0; i < bufSize; i++) {
        bcc2 ^= buf[i];
    }

    // frame is flag a c bcc1 data bcc2 flag
    unsigned char frame[2 * MAX_PAYLOAD_SIZE + 10];
    int frameLen = 0;

    frame[frameLen++] = FLAG;
    frame[frameLen++] = ADDR_TX_CMD;
    frame[frameLen++] = ctrlField;
    frame[frameLen++] = ADDR_TX_CMD ^ ctrlField; // bcc1

    // stuffing of 0x7e and 0x7d inside the data
    for (int i = 0; i < bufSize; i++) {
        if (buf[i] == FLAG) {
            frame[frameLen++] = ESC;
            frame[frameLen++] = FLAG ^ MOD_ESC;
        } else if (buf[i] == ESC) {
            frame[frameLen++] = ESC;
            frame[frameLen++] = ESC ^ MOD_ESC;
        } else {
            frame[frameLen++] = buf[i];
        }
    }

    // bcc2 can also be 0x7e or 0x7d so it gets stuffed too
    if (bcc2 == FLAG) {
        frame[frameLen++] = ESC;
        frame[frameLen++] = FLAG ^ MOD_ESC;
    } else if (bcc2 == ESC) {
        frame[frameLen++] = ESC;
        frame[frameLen++] = ESC ^ MOD_ESC;
    } else {
        frame[frameLen++] = bcc2;
    }

    frame[frameLen++] = FLAG;

    // stop and wait so only one frame at a time
    // the sequence number only changes after the right rr
    LinkState state = STATE_START;
    unsigned char byte;
    unsigned char receivedControl = 0x00;
    int acknowledged = FALSE;

    alarmCount = 0;
    alarmTriggered = FALSE;

    // first send happens here the rest are after a timeout or a rej
    writeBytesSerialPort(frame, frameLen);
    stats.totalFramesSent++;
    alarm(connectionParams.timeout);

    while (!acknowledged && alarmCount <= connectionParams.nRetransmissions)
    {
        if (alarmTriggered == TRUE) {
            printf("[Tx llSend] Timeout for I(%d). Retransmitting (%d/%d)...\n",
                   txSequence, alarmCount, connectionParams.nRetransmissions);
            writeBytesSerialPort(frame, frameLen);
            stats.totalFramesSent++;
            stats.totalIFrameRetries++;
            alarmTriggered = FALSE;
            state = STATE_START;
            alarm(connectionParams.timeout);
        }

        int res = readByteSerialPort(&byte);
        if (res <= 0) continue;

        // read the answer from the receiver
        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;

            case STATE_FLAG_RCV:
                if (byte == ADDR_TX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;

            case STATE_A_RCV:
                // rr for the next frame or rej or an old rr
                if (byte == expectedRR || byte == currentREJ || byte == previousRR) {
                    receivedControl = byte;
                    state = STATE_C_RCV;
                } else if (byte == FLAG) {
                    state = STATE_FLAG_RCV;
                } else {
                    state = STATE_START;
                }
                break;

            case STATE_C_RCV:
                if (byte == (ADDR_TX_CMD ^ receivedControl)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;

            case STATE_BCC1_OK:
                if (byte == FLAG) {
                    if (receivedControl == expectedRR) {
                        // got the right rr so the frame arrived
                        acknowledged = TRUE;
                    } 
                    else if (receivedControl == currentREJ) {
                        // rej means resend right away no need to wait for the timeout
                        printf("[Tx llSend] REJ(%d) received. Retransmitting immediately...\n", txSequence);
                        stats.totalREJReceived++;
                        stats.totalIFrameRetries++;
                        alarm(0);
                        writeBytesSerialPort(frame, frameLen);
                        stats.totalFramesSent++;
                        state = STATE_START;
                        alarm(connectionParams.timeout);
                    }
                    else {
                        // old rr so just ignore it
                        state = STATE_START;
                    }
                } else {
                    state = STATE_START;
                }
                break;

            default:
                break;
        }
    }

    alarm(0);

    if (!acknowledged) {
        fprintf(stderr, "[Tx llSend] Error: Frame I(%d) unacknowledged after maximum retries.\n", txSequence);
        return -1;
    }

    stats.totalDataBytes += bufSize;
    txSequence = 1 - txSequence; // next frame uses the other number
    return bufSize;
}

////////////////////////////////////////////////
// LLRECEIVE
////////////////////////////////////////////////
int llReceive(unsigned char *packet)
{
    // raw bytes of the data field still stuffed
    LinkState state = STATE_START;
    unsigned char byte;
    unsigned char receivedControl = 0;
    unsigned char rawData[2 * MAX_PAYLOAD_SIZE + 10];
    int rawLen = 0;

    // if nothing arrives for this long the tx gave up
    int silenceLimit = connectionParams.timeout * (connectionParams.nRetransmissions + 2);
    alarmTriggered = FALSE;
    alarm(silenceLimit);

    while (TRUE)
    {
        if (readByteSerialPort(&byte) <= 0) {
            if (alarmTriggered) {
                fprintf(stderr, "[Rx llReceive] Nothing received for %d s. Tx gave up.\n", silenceLimit);
                linkLost = TRUE;
                return -1;
            }
            continue;
        }
        alarm(silenceLimit); // got a byte so restart the timer

        // header first only the data part is stuffed
        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;

            case STATE_FLAG_RCV:
                if (byte == ADDR_TX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;

            case STATE_A_RCV:
                if (byte == CTRL_I0 || byte == CTRL_I1) {
                    receivedControl = byte;
                    state = STATE_C_RCV;
                } 
                else if (byte == CTRL_SET) {
                    // ua got lost so send it again
                    unsigned char ua[5] = {FLAG, ADDR_TX_CMD, CTRL_UA, ADDR_TX_CMD ^ CTRL_UA, FLAG};
                    writeBytesSerialPort(ua, 5);
                    state = STATE_START;
                } 
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;

            case STATE_C_RCV:
                if (byte == (ADDR_TX_CMD ^ receivedControl)) {
                    state = STATE_READ_DATA;
                    rawLen = 0;
                } else if (byte == FLAG) {
                    state = STATE_FLAG_RCV;
                } else {
                    state = STATE_START;
                }
                break;

            case STATE_READ_DATA:
                if (byte == FLAG) {
                    if (rawLen == 0) {
                        // two flags in a row keep waiting
                        state = STATE_FLAG_RCV;
                        break;
                    }

                    // undo the stuffing
                    unsigned char destuffed[MAX_PAYLOAD_SIZE + 5];
                    int destuffedLen = 0;
                    int escapeActive = FALSE;
                    int errorOccurred = FALSE;

                    for (int i = 0; i < rawLen; i++) {
                        if (rawData[i] == ESC) {
                            escapeActive = TRUE;
                        } else if (escapeActive) {
                            destuffed[destuffedLen++] = rawData[i] ^ MOD_ESC;
                            escapeActive = FALSE;
                        } else {
                            destuffed[destuffedLen++] = rawData[i];
                        }

                        if (destuffedLen > MAX_PAYLOAD_SIZE + 1) {
                            errorOccurred = TRUE;
                            break;
                        }
                    }

                    if (errorOccurred || destuffedLen < 1) {
                        state = STATE_START;
                        break;
                    }

                    // last byte is the bcc2 and the rest is the data
                    unsigned char receivedBCC2 = destuffed[destuffedLen - 1];
                    int payloadSize = destuffedLen - 1;

                    // check bcc2
                    unsigned char calculatedBCC2 = 0x00;
                    for (int i = 0; i < payloadSize; i++) {
                        calculatedBCC2 ^= destuffed[i];
                    }

                    // check if its a duplicate first so the same data
                    // isnt delivered twice when the rr got lost
                    unsigned char frameNs = (receivedControl == CTRL_I0) ? 0 : 1;
                    int bcc2Valid = (calculatedBCC2 == receivedBCC2);

                    if (frameNs != rxExpected) {
                        // duplicate so throw away the data and send rr again
                        unsigned char ackCtrl = (rxExpected == 0) ? CTRL_RR0 : CTRL_RR1;
                        unsigned char rrFrame[5] = {FLAG, ADDR_TX_CMD, ackCtrl, ADDR_TX_CMD ^ ackCtrl, FLAG};
                        writeBytesSerialPort(rrFrame, 5);
                        printf("[Rx llReceive] Duplicate frame I(%d). Resending RR(%d).\n", frameNs, rxExpected);
                        state = STATE_START;
                    }
                    else if (bcc2Valid) {
                        // new frame and the data is ok
                        rxExpected = 1 - rxExpected; // now wait for the other number
                        unsigned char ackCtrl = (rxExpected == 0) ? CTRL_RR0 : CTRL_RR1;
                        unsigned char rrFrame[5] = {FLAG, ADDR_TX_CMD, ackCtrl, ADDR_TX_CMD ^ ackCtrl, FLAG};
                        writeBytesSerialPort(rrFrame, 5);

                        memcpy(packet, destuffed, payloadSize);
                        stats.totalDataBytes += payloadSize;
                        alarm(0);
                        return payloadSize;
                    }
                    else {
                        // new frame but the data has errors so send rej
                        unsigned char rejCtrl = (frameNs == 0) ? CTRL_REJ0 : CTRL_REJ1;
                        unsigned char rejFrame[5] = {FLAG, ADDR_TX_CMD, rejCtrl, ADDR_TX_CMD ^ rejCtrl, FLAG};
                        writeBytesSerialPort(rejFrame, 5);
                        printf("[Rx llReceive] Corrupted payload on I(%d). Sent REJ(%d).\n", frameNs, frameNs);
                        state = STATE_START;
                    }
                } 
                else {
                    if (rawLen < (int)sizeof(rawData) - 1) {
                        rawData[rawLen++] = byte;
                    } else {
                        // frame too big
                        state = STATE_START;
                    }
                }
                break;

            default:
                break;
        }
    }
}

////////////////////////////////////////////////
// LLCLOSE
////////////////////////////////////////////////
int llCloseTx()
{
    // tx sends disc waits for the disc from rx and then sends ua
    unsigned char discTx[5] = {FLAG, ADDR_TX_CMD, CTRL_DISC, ADDR_TX_CMD ^ CTRL_DISC, FLAG};
    clock_gettime(CLOCK_MONOTONIC, &stats.endTime); // transfer is done so stop counting the time

    LinkState state = STATE_START;
    unsigned char byte;
    alarmCount = 0;
    alarmTriggered = FALSE;

    // resend disc until the disc from rx arrives
    while (state != STATE_STOP && alarmCount <= connectionParams.nRetransmissions)
    {
        if (alarmTriggered == FALSE && alarmCount == 0 && state == STATE_START) {
            writeBytesSerialPort(discTx, 5);
            stats.totalFramesSent++;
            alarm(connectionParams.timeout);
        }
        else if (alarmTriggered == TRUE) {
            printf("[Tx llclose] Retransmitting DISC (retry %d/%d)...\n", 
                   alarmCount, connectionParams.nRetransmissions);
            writeBytesSerialPort(discTx, 5);
            stats.totalFramesSent++;
            alarmTriggered = FALSE;
            state = STATE_START;
            alarm(connectionParams.timeout);
        }

        if (readByteSerialPort(&byte) <= 0) continue;

        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;
            case STATE_FLAG_RCV:
                if (byte == ADDR_RX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;
            case STATE_A_RCV:
                if (byte == CTRL_DISC) state = STATE_C_RCV;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_C_RCV:
                if (byte == (ADDR_RX_CMD ^ CTRL_DISC)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_BCC1_OK:
                if (byte == FLAG) state = STATE_STOP;
                else state = STATE_START;
                break;
            default:
                break;
        }
    }

    alarm(0);

    if (state != STATE_STOP) {
        fprintf(stderr, "[Tx llclose] Did not receive DISC from Rx.\n");
        closeSerialPort();
        return -1;
    }

    // last ua to finish the disconnect
    unsigned char uaTx[5] = {FLAG, ADDR_RX_CMD, CTRL_UA, ADDR_RX_CMD ^ CTRL_UA, FLAG};
    writeBytesSerialPort(uaTx, 5);
    stats.totalFramesSent++;
    sleep(1); // wait a bit so the ua actually goes out

    printStatistics("Tx");

    return closeSerialPort();
}

int llCloseRx()
{
    // wait for disc from tx then send our disc and wait for ua
    LinkState state = STATE_START;
    unsigned char byte;

    clock_gettime(CLOCK_MONOTONIC, &stats.endTime);

    // llreceive already gave up so just close the port
    if (linkLost) {
        printStatistics("Rx");
        closeSerialPort();
        return -1;
    }

    int silenceLimit = connectionParams.timeout * (connectionParams.nRetransmissions + 2);
    alarmTriggered = FALSE;
    alarm(silenceLimit);

    // phase 1 wait for disc from tx and if an i frame arrives again
    // the last rr got lost so send it again
    while (state != STATE_STOP) {
        if (readByteSerialPort(&byte) <= 0) {
            if (alarmTriggered) {
                fprintf(stderr, "[Rx llclose] No DISC from Tx for %d s. Giving up.\n", silenceLimit);
                printStatistics("Rx");
                closeSerialPort();
                return -1;
            }
            continue;
        }
        alarm(silenceLimit); // got a byte so restart the timer

        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;
            case STATE_FLAG_RCV:
                if (byte == ADDR_TX_CMD) state = STATE_A_RCV;
                else if (byte != FLAG) state = STATE_START;
                break;
            case STATE_A_RCV:
                if (byte == CTRL_DISC) state = STATE_C_RCV;
                else if (byte == CTRL_I0 || byte == CTRL_I1) {
                    // send the last rr again
                    unsigned char ackCtrl = (rxExpected == 0) ? CTRL_RR0 : CTRL_RR1;
                    unsigned char rrFrame[5] = {FLAG, ADDR_TX_CMD, ackCtrl, ADDR_TX_CMD ^ ackCtrl, FLAG};
                    writeBytesSerialPort(rrFrame, 5);
                    state = STATE_START;
                }
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_C_RCV:
                if (byte == (ADDR_TX_CMD ^ CTRL_DISC)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_BCC1_OK:
                if (byte == FLAG) state = STATE_STOP;
                else state = STATE_START;
                break;
            default:
                break;
        }
    }

    alarm(0);

    // phase 2 send our disc and wait for the last ua
    unsigned char discRx[5] = {FLAG, ADDR_RX_CMD, CTRL_DISC, ADDR_RX_CMD ^ CTRL_DISC, FLAG};

    setupAlarm();
    state = STATE_START;
    alarmCount = 0;
    alarmTriggered = FALSE;

    while (state != STATE_STOP && alarmCount <= connectionParams.nRetransmissions)
    {
        if (alarmTriggered == FALSE && alarmCount == 0 && state == STATE_START) {
            writeBytesSerialPort(discRx, 5);
            alarm(connectionParams.timeout);
        }
        else if (alarmTriggered == TRUE) {
            printf("[Rx llclose] Retransmitting DISC (retry %d/%d)...\n", 
                   alarmCount, connectionParams.nRetransmissions);
            writeBytesSerialPort(discRx, 5);
            alarmTriggered = FALSE;
            state = STATE_START;
            alarm(connectionParams.timeout);
        }

        if (readByteSerialPort(&byte) <= 0) continue;

        switch (state) {
            case STATE_START:
                if (byte == FLAG) state = STATE_FLAG_RCV;
                break;
            case STATE_FLAG_RCV:
                if (byte == ADDR_RX_CMD) state = STATE_A_RCV;
                else if (byte == ADDR_TX_CMD) {
                    // tx sent disc again so answer again
                    writeBytesSerialPort(discRx, 5);
                    state = STATE_START;
                }
                else if (byte != FLAG) state = STATE_START;
                break;
            case STATE_A_RCV:
                if (byte == CTRL_UA) state = STATE_C_RCV;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_C_RCV:
                if (byte == (ADDR_RX_CMD ^ CTRL_UA)) state = STATE_BCC1_OK;
                else if (byte == FLAG) state = STATE_FLAG_RCV;
                else state = STATE_START;
                break;
            case STATE_BCC1_OK:
                if (byte == FLAG) state = STATE_STOP;
                else state = STATE_START;
                break;
            default:
                break;
        }
    }

    alarm(0);

    int uaReceived = (state == STATE_STOP);
    if (!uaReceived) fprintf(stderr, "[Rx llclose] Final UA from Tx not received.\n");

    printStatistics("Rx");

    if (closeSerialPort() < 0) return -1;
    return uaReceived ? 0 : -1;
}