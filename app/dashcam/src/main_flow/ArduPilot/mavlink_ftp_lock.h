#pragma once

#include <stdbool.h>

/*
  the card lock.  The FTP task holds it from checking that a path
  isn't in use to changing the card there; other tasks hold it while
  they create, close or remove a file FTP could act on (the remote
  logger's logs, the photo being saved), so that can't happen between
  FTP's check and its change.  It is made at startup by
  mavlink_ftp_init().  mavlink_ftp_card_lock() returns whether it took
  the lock, to be passed to mavlink_ftp_card_unlock(), so a lock that
  wasn't taken is never given back
 */
bool mavlink_ftp_card_lock(void);
void mavlink_ftp_card_unlock(bool locked);

/*
  is the file at name open in an MAVLink FTP session?  Call it with
  the card lock held, before creating the file over: FatFs here has no
  locking, so FTP's handle would write its idea of the file back over
  the new one
 */
bool mavlink_ftp_file_open(const char *name);

/*
  keep MAVLink FTP off the card while it is formatted or tested:
  pause waits for the request in progress and closes FTP's files
 */
void mavlink_ftp_pause(void);
void mavlink_ftp_resume(void);
