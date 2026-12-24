// rcom 2026 2027
// application layer protocol

#include "application_layer.h"
#include "link_layer.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// the first byte of the packet says what type it is
#define CTRL_START 0x01
#define CTRL_DATA  0x02
#define CTRL_END   0x03

// start and end use tlv type length value
#define TYPE_FILE_SIZE 0x00
#define TYPE_FILE_NAME 0x01

// max data per packet
// packet max is 1000 bytes and the header is 3 so 997 bytes of file
#define CHUNK_SIZE (MAX_PAYLOAD_SIZE - 3)

void applicationLayer(const char *serialPort, const char *role, int baudRate,
                      int nTries, int timeout, const char *filename)
{
    // settings for the link layer
    LinkLayer llParameters = {
        .baudRate = baudRate,
        .nRetransmissions = nTries,
        .timeout = timeout,
    };
    strncpy(llParameters.serialPort, serialPort, sizeof(llParameters.serialPort) - 1);

    if (strcmp(role, "tx") == 0)
    {
        // open the file before opening the connection
        FILE *file = fopen(filename, "rb");
        if (file == NULL) {
            perror("[App Tx] Error opening input file");
            return;
        }

        // get the file size and go back to the start
        fseek(file, 0, SEEK_END);
        long fileSize = ftell(file);
        fseek(file, 0, SEEK_SET);

        if (llOpenTx(llParameters) < 0) {
            fprintf(stderr, "[App Tx] Failed to initialize Data Link Layer.\n");
            fclose(file);
            return;
        }

        // start packet with the size and the name
        unsigned char controlPacket[MAX_PAYLOAD_SIZE];
        int nameLen = strlen(filename);
        int cpLen = 0;

        controlPacket[cpLen++] = CTRL_START;
        
        // file size in 4 bytes most significant first
        controlPacket[cpLen++] = TYPE_FILE_SIZE;
        controlPacket[cpLen++] = 4; // 4 bytes
        controlPacket[cpLen++] = (fileSize >> 24) & 0xFF;
        controlPacket[cpLen++] = (fileSize >> 16) & 0xFF;
        controlPacket[cpLen++] = (fileSize >> 8) & 0xFF;
        controlPacket[cpLen++] = fileSize & 0xFF;

        // file name
        controlPacket[cpLen++] = TYPE_FILE_NAME;
        controlPacket[cpLen++] = nameLen;
        memcpy(&controlPacket[cpLen], filename, nameLen);
        cpLen += nameLen;

        printf("[App Tx] Sending START packet (%ld bytes, name '%s')...\n", fileSize, filename);
        if (llSend(controlPacket, cpLen) < 0) {
            fprintf(stderr, "[App Tx] Failed to send START packet.\n");
            fclose(file);
            llCloseTx();
            return;
        }

        // data packets are c l2 l1 and then the data
        unsigned char dataPacket[MAX_PAYLOAD_SIZE];
        int bytesRead = 0;
        long totalSent = 0;

        while ((bytesRead = fread(&dataPacket[3], 1, CHUNK_SIZE, file)) > 0)
        {
            dataPacket[0] = CTRL_DATA;
            dataPacket[1] = (bytesRead >> 8) & 0xFF; // l2
            dataPacket[2] = bytesRead & 0xFF;        // l1

            if (llSend(dataPacket, bytesRead + 3) < 0) {
                fprintf(stderr, "[App Tx] Error transmitting file chunk.\n");
                fclose(file);
                llCloseTx();
                return;
            }
            totalSent += bytesRead;
        }

        // end is the same as start only c changes
        controlPacket[0] = CTRL_END;
        printf("[App Tx] File data complete (%ld bytes). Sending END packet...\n", totalSent);
        if (llSend(controlPacket, cpLen) < 0) {
            fprintf(stderr, "[App Tx] Failed to send END packet.\n");
        }

        fclose(file);
        llCloseTx();
    }
    else if (strcmp(role, "rx") == 0)
    {
        if (llOpenRx(llParameters) < 0) {
            fprintf(stderr, "[App Rx] Failed to initialize Data Link Layer.\n");
            return;
        }

        // each llreceive gives one packet
        unsigned char packet[MAX_PAYLOAD_SIZE];
        FILE *outputFile = NULL;
        long announcedSize = 0;
        long totalReceived = 0;
        int transferComplete = FALSE;

        while (!transferComplete)
        {
            int packetLen = llReceive(packet);
            if (packetLen < 0) {
                fprintf(stderr, "[App Rx] llReceive reported fatal error.\n");
                break;
            }

            unsigned char packetType = packet[0];

            if (packetType == CTRL_START)
            {
                // read the tlvs after the c byte
                int idx = 1;
                while (idx < packetLen) {
                    unsigned char type = packet[idx++];
                    unsigned char len = packet[idx++];
                    if (type == TYPE_FILE_SIZE) {
                        announcedSize = 0;
                        for (int k = 0; k < len; k++) {
                            announcedSize = (announcedSize << 8) | packet[idx + k];
                        }
                    }
                    idx += len;
                }

                outputFile = fopen(filename, "wb");
                if (outputFile == NULL) {
                    perror("[App Rx] Error creating destination file");
                    break;
                }
                printf("[App Rx] START packet accepted. Expected size: %ld bytes.\n", announcedSize);
            }
            else if (packetType == CTRL_DATA)
            {
                // ignore data if start didnt come yet
                if (outputFile == NULL) continue;

                // check if the size matches before writing
                int dataLen = (packet[1] << 8) | packet[2];
                if (dataLen != packetLen - 3) {
                    fprintf(stderr, "[App Rx] Corrupted packet length header discarded.\n");
                    continue;
                }

                fwrite(&packet[3], 1, dataLen, outputFile);
                totalReceived += dataLen;
            }
            else if (packetType == CTRL_END)
            {
                // end of the transfer the size is checked after
                transferComplete = TRUE;
                printf("[App Rx] END packet received.\n");
            }
        }

        if (outputFile != NULL) fclose(outputFile);

        if (transferComplete) {
            if (totalReceived == announcedSize) {
                printf("[App Rx] SUCCESS: Received %ld of %ld bytes exactly.\n", totalReceived, announcedSize);
            } else {
                fprintf(stderr, "[App Rx] WARNING: Size mismatch! Received: %ld, Expected: %ld\n", 
                        totalReceived, announcedSize);
            }
        }

        llCloseRx();
    }
}