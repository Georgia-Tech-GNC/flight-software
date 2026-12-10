/**
 * @file    cmd.h
 * @brief   Console commands. console.c maps the typed names to these functions.
 *
 * Commands without arguments take no parameters. Commands with arguments get
 * the first word after the name and the rest of the line (see console.c); both
 * are empty strings when not typed. Every command prints its own result and
 * errors on the UART, and checks that littlefs is mounted when it needs it.
 */

#ifndef CMD_H
#define CMD_H

/*****************************************************************************/
/* USB drive                                                                 */
/*****************************************************************************/

/** @brief "usbon": unmounts littlefs and gives the flash to the laptop over USB (read-only drive). */
void cmd_usbon(void);

/** @brief "usboff": takes the flash back from the laptop and mounts littlefs (lfs_start()). */
void cmd_usboff(void);

/*****************************************************************************/
/* Raw flash (below littlefs)                                                */
/*****************************************************************************/

/**
 * @brief "ftest": prints the JEDEC ID, writes a test string to the last sector,
 *        reads it back with all five read modes, and reads the ID on 1, 2 and 4 lines.
 * @warning Erases the last sector of the chip: run "format" afterwards if
 *          littlefs was using it.
 */
void cmd_ftest(void);

/**
 * @brief "fscan": reads the whole chip and lists every 4 KB block that is not
 *        blank, comparing w25q_read() and 1-line reads of the first non-blank bytes.
 *        Read only.
 */
void cmd_fscan(void);

/**
 * @brief "fdump [addr] [len]": prints the raw chip as an xxd hex dump, read
 *        straight from the driver with 1-line reads, so it works even when
 *        littlefs is broken. Lines that are all 0xFF are left out.
 *
 * Without arguments it dumps the whole chip. addr and len take decimal or 0x
 * hex and are rounded out to whole 16-byte lines. Read only. Rebuild a binary
 * on the laptop with: grep -a '^[0-9a-f]\{8\}: ' log.txt | xxd -r - chip.bin
 * (pre-fill chip.bin with 0xFF first, see the README).
 *
 * @param addr_arg  Start address (default 0).
 * @param len_arg   Number of bytes (default: to the end of the chip).
 */
void cmd_fdump(const char *addr_arg, const char *len_arg);

/*****************************************************************************/
/* littlefs                                                                  */
/*****************************************************************************/

/**
 * @brief "ls [dir]": lists a folder (the root by default) and the blocks used.
 * @param path  Folder to list, empty for the root.
 * @param rest  Must be empty.
 */
void cmd_ls(const char *path, const char *rest);

/** @brief "format": erases the filesystem (all files) and mounts a new empty one. */
void cmd_format(void);

/** @brief "mount": mounts the filesystem on the chip. Never formats. */
void cmd_mount(void);

/** @brief "unmount": unmounts the filesystem (files are already on the chip). */
void cmd_unmount(void);

/**
 * @brief "lfsstress": writes 256 KB in 64 B writes with a sync every 4 KB, reads
 *        it back and checks it. Prints write and read speed, and the slowest
 *        write and sync. Deletes its file afterwards.
 */
void cmd_lfsstress(void);

/** @brief "post": runs the power-on self-test (post_run()) and logs each check. */
void cmd_post(void);

/** @brief "lfsprep": pre-erases every free block that is not blank (lfs_prepare_cmd()). */
void cmd_lfsprep(void);

/*****************************************************************************/
/* Files                                                                     */
/*****************************************************************************/

/**
 * @brief "read <file>": prints a file (\\n is sent as \\r\\n) and its size.
 * @param file  Path of the file.
 * @param rest  Must be empty.
 */
void cmd_read(const char *file, const char *rest);

/**
 * @brief "cp <src> <dest>": copies a file; dest is replaced if it exists.
 * @param src   Path of the source file.
 * @param dest  Path of the copy (one word).
 */
void cmd_cp(const char *src, const char *dest);

/**
 * @brief "rm <file>": deletes a file or an empty folder after the user types "yes".
 * @param file  Path to delete.
 * @param rest  Must be empty.
 */
void cmd_rm(const char *file, const char *rest);

/**
 * @brief "write <file> <text>": replaces the file with the text and a newline.
 * @param file  Path of the file (its folder must exist).
 * @param text  The rest of the line, spaces included.
 */
void cmd_write(const char *file, const char *text);

/**
 * @brief "mkdir <dir>": creates a folder; its parent must exist.
 * @param dir   Path of the new folder.
 * @param rest  Must be empty.
 */
void cmd_mkdir(const char *dir, const char *rest);

/**
 * @brief "mv <src> <dest>": renames or moves a file or folder (no data copied).
 *        An existing dest file is replaced; an existing dest folder must be empty.
 * @param src   Current path.
 * @param dest  New path (one word).
 */
void cmd_mv(const char *src, const char *dest);

/**
 * @brief "xxd <file> [len]": prints the first len bytes of a file (default 256)
 *        in xxd format. For binary files like log.bin, where read prints garbage.
 * @param file     Path of the file.
 * @param len_arg  Bytes to show, decimal or 0x hex (empty: 256).
 */
void cmd_xxd(const char *file, const char *len_arg);

/**
 * @brief "ferase": erases the whole chip with one Chip Erase command (w25q_erase_chip()),
 *        after the user types "yes". Unmounts littlefs first; run "format" after.
 *        Takes 40 s typical, up to 200 s. Refused in usb mode.
 */
void cmd_ferase(void);

/*****************************************************************************/
/* Logging                                                                   */
/*****************************************************************************/

/**
 * @brief "logcsv <logfreq> <time>": appends a CSV line of 50 counting floats to
 *        data.csv, logfreq times a second for time seconds. Sampling and writing
 *        share one loop, so a slow write delays the next lines (none are skipped).
 * @param freq_arg  Lines per second, 1 to 2000.
 * @param time_arg  Duration in seconds, 1 to 3600.
 */
void cmd_logcsv(const char *freq_arg, const char *time_arg);

/**
 * @brief "logbin <logfreq> <time>": the real-time logger. A high-priority sampler
 *        task puts each sample into a 16 KB RAM ring buffer; this command writes
 *        the buffer to data.bin and syncs once a second. Sampling continues during
 *        flash stalls; dropped samples (buffer full) are counted.
 * @param freq_arg  Samples per second, 1 to 2000.
 * @param time_arg  Duration in seconds, 1 to 3600.
 * @note  The sampler runs on the 1 ms FreeRTOS tick: the average rate is exact,
 *        but samples come in bursts of up to logfreq/1000 per tick (time stamps
 *        come from seq: t = seq / logfreq). Record format: uint32 seq + 50
 *        float32, little endian, 204 B. Convert with fusb.py --read data.bin --csv.
 */
void cmd_logbin(const char *freq_arg, const char *time_arg);

/*****************************************************************************/
/* Console                                                                   */
/*****************************************************************************/

/** @brief "fhelp": lists every command with what it does. */
void cmd_fhelp(void);

/**
 * @brief "logstat": prints the logger's state (logging, paused or stopped), the
 *        bytes written this session, dropped writes, log.bin's size and the room
 *        left on the flash before the logger stops.
 */
void cmd_logstat(void);

/** @brief "exit": closes the console and resumes the logger. */
void cmd_exit(void);

#endif /* CMD_H */