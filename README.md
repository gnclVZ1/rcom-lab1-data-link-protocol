# Data link protocol over a serial port

A C program that sends a file from one computer to another over an RS-232 serial cable. The file arrives intact even if the line is noisy or the cable is unplugged for a few seconds during the transfer.

To do that, it implements its own data link protocol (Stop-and-Wait, with framing, error detection, acknowledgements and retransmission) and a small file transfer application on top of it.

This is the first lab project of Computer Networks (RCOM), L.EIC, FEUP, 2026/27. The second one is [an FTP download client](https://github.com/gnclVZ1/rcom-lab2-ftp-client).

## Run it

You need Linux, `gcc` and `make`. You don't need a serial cable: the `cable` program uses `socat` to create two virtual serial ports and connect them.

```sh
sudo apt install socat
make
```

Then use three terminals, in this order:

```sh
make run_cable                            # 1. virtual cable, leave it running
make run_rx RX_SERIAL_PORT=/tmp/ttyS11    # 2. receiver
make run_tx TX_SERIAL_PORT=/tmp/ttyS10    # 3. transmitter, sends penguin.gif
```

`make check_files` compares `penguin.gif` with the received `penguin-received.gif`.

To use real serial ports, another speed or another file, call the program directly:

```sh
./bin/main <serial port> <baud rate> tx|rx <file>
```

### Breaking the line on purpose

Type these commands in the virtual cable's terminal:

| Command | Effect |
|---|---|
| `off` and `on` | unplugs and plugs in the cable |
| `ber 0.0001` | flips each bit with this probability |
| `baud 38400` | sets the line speed (default 9600), which must match the program's |
| `prop 300000` | adds a propagation delay, in microseconds |

Set `baud` and `prop` before the transfer starts.

## How it works

The code has three layers, and each one only talks to the one below it:

| Layer | File | Job |
|---|---|---|
| Application | `src/application_layer.c` | Sends the file as a START packet (size and name), data packets of up to 997 bytes and an END packet. The receiver writes the file and checks its size. |
| Data link | `src/link_layer.c` | Delivers each packet exactly once and in order: `llOpenTx`/`llOpenRx`, `llSend`, `llReceive`, `llCloseTx`/`llCloseRx`. |
| Serial port | `src/serial_port.c` | Reads and writes bytes on the port. |

### Frames

```
Control frame       F | A | C | BCC1 | F
Information frame   F | A | C | BCC1 | data | BCC2 | F
```

- **F** (`0x7E`) marks the start and the end of a frame. When `0x7E` or `0x7D` appears in the data, it is sent as `0x7D` followed by the byte XOR `0x20` (byte stuffing).
- **A** is `0x03` for the transmitter's commands and the replies to them, and `0x01` for the receiver's commands and the replies to them.
- **C** says what the frame is.
- **BCC1** (A XOR C) protects the header, and **BCC2** (XOR of all the data bytes) protects the data.

| Frame | C | Meaning |
|---|---|---|
| SET | `0x03` | open the connection |
| UA | `0x07` | confirm SET or DISC |
| I(0), I(1) | `0x00`, `0x80` | data, numbered 0 and 1 in turn |
| RR(0), RR(1) | `0xAA`, `0xAB` | received, ready for this number |
| REJ(0), REJ(1) | `0x54`, `0x55` | this frame arrived damaged, send it again |
| DISC | `0x0B` | close the connection |

### A transfer

```
Transmitter                Receiver
     | ------- SET --------> |
     | <------ UA ---------- |   connection open
     | ------- I(0) -------> |
     | <------ RR(1) ------- |   frame 0 is fine, send 1
     | ------- I(1) -------> |
     | <------ REJ(1) ------ |   damaged, send it again
     | ------- I(1) -------> |
     | <------ RR(0) ------- |
     | ------- DISC -------> |
     | <------ DISC -------- |
     | ------- UA ---------> |   connection closed
```

### When something goes wrong

| Problem | What happens |
|---|---|
| No reply arrives | After 4 s the frame is sent again. The transmitter gives up after 3 retries. |
| The data is damaged | The receiver answers REJ and the frame is sent again at once. This does not use up a retry. |
| The header is damaged | The receiver ignores the frame and the timeout takes care of it. |
| An acknowledgement is lost | The same frame arrives twice. The receiver notices the repeated number, throws the copy away and acknowledges it again. |
| The transmitter disappears | The receiver stops after 20 s of silence. |

## Test results

These runs used the virtual cable and `penguin.gif` (10,968 bytes), except where noted. The received file was identical to the original in all of them.

| Test | Result |
|---|---|
| Clean line, 9600 bit/s | 11.7 s, efficiency 0.78 |
| Clean line, 115200 bit/s | 1.0 s, efficiency 0.78 |
| Bit error rate of 10⁻⁴, 38400 bit/s | 12 damaged frames, all recovered with REJ |
| Cable unplugged for 5 s, 9600 bit/s | recovered after 2 timeouts and 1 REJ |
| 60 kB file made mostly of `0x7E` and `0x7D` | delivered with every such byte stuffed |

Efficiency is the useful bit rate divided by the line speed. It cannot go above 0.80 here, because each byte takes 10 bits on the line.

## Known limits

- BCC2 is a single XOR byte, as the assignment specifies, so two errors in the same bit position cancel out. In tests with bit error rates of 1.5·10⁻⁴ and 3·10⁻⁴, a few wrong bytes got through.
- Stop-and-Wait sends one frame and then waits for the reply, so it is slow on long links. With a 300 ms propagation delay at 38400 bit/s, efficiency drops to 0.20.

## Authors

[gnclVZ1](https://github.com/gnclVZ1) and [pikenotb](https://github.com/pikenotb) wrote `src/link_layer.c` and `src/application_layer.c`. The other files are starter code provided by the course. `cable/cable.c` is by Manuel Ricardo, Eduardo Nuno Almeida and Rui Prior.
