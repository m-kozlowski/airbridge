#!/usr/bin/env python3
"""Upload a file to an absolute SD path, without installing firmware.

Example: airbridge_upload.py airbridge image.bin --path /test/image.bin --overwrite
"""

import argparse
from contextlib import closing
import http.client
import os
from pathlib import Path
import sys
import time
from urllib.parse import urlencode

from airbridge_flash import FlashError as UploadError
from airbridge_flash import auth_header, connection, decode_response, parse_target, request_json
from airbridge_flash import emit, finish_status, print_progress, update_status


CHUNK_SIZE = 4096
MAX_CHUNK_SIZE = 64 * 1024
MAX_FILE_BYTES = 0xffffffff


def connect_chunk(target, timeout):
    # Three connects and both delays fit within the device's 30 s input timeout.
    for attempt in range(3):
        conn = connection(target, min(timeout, 3))
        try:
            conn.connect()
            conn.sock.settimeout(timeout)
            return conn
        except (OSError, http.client.HTTPException) as error:
            conn.close()
            if attempt == 2:
                raise UploadError(f'could not connect; chunk not sent: {error}') from error
            time.sleep(2 ** attempt)


def confirm_final_chunk(target, upload_id, destination, size, auth, timeout):
    if upload_id is None:
        raise UploadError('final response lost before upload ID was received; outcome unknown')
    deadline = time.monotonic() + min(timeout, 15)
    while (remaining := deadline - time.monotonic()) > 0:
        try:
            reply = request_json(target, 'GET', '/api/status', auth, min(remaining, 3))
        except (OSError, http.client.HTTPException):
            pass
        else:
            status = reply.get('file_upload')
            if (not isinstance(status, dict) or status.get('id') != upload_id or
                    status.get('path') != destination or status.get('sd') is not True):
                raise UploadError(f'upload {upload_id} is not in device status; outcome unknown')
            if status.get('error'):
                raise UploadError(f"upload {upload_id} failed: {status['error']}")
            if status.get('active') is False:
                if status.get('ready') is True and status.get('written') == size and status.get('size') == size:
                    return
                raise UploadError(f'upload {upload_id} stopped without confirming all bytes')
        time.sleep(max(0, min(0.5, deadline - time.monotonic())))
    raise UploadError(f'no final status for upload {upload_id}; outcome unknown')


def upload(target, source, destination, overwrite=False, auth=None, timeout=60):
    if not destination.startswith('/') or destination == '/':
        raise UploadError('destination must be an absolute SD file path')
    with Path(source).open('rb') as stream:
        size = os.fstat(stream.fileno()).st_size
        if size > MAX_FILE_BYTES:
            raise UploadError('file exceeds the FAT32 size limit')
        offset, upload_id = 0, None
        chunk_size = CHUNK_SIZE
        if size:
            print_progress(target, 0, size, force=True)
        else:
            update_status(target, 'uploading: 0 B', force=True)
        while True:
            data = stream.read(min(chunk_size, size - offset))
            if len(data) != min(chunk_size, size - offset):
                raise UploadError('source file became shorter during upload')
            end = offset + len(data)
            final = end == size
            if final and stream.read(1):
                raise UploadError('source file grew during upload')
            query = dict(offset=offset, final=int(final))
            if upload_id is None:
                query.update(path=destination, size=size, overwrite=int(overwrite))
            else:
                query['id'] = upload_id
            headers = {'Content-Type': 'application/octet-stream', 'Accept': 'application/json'}
            if auth:
                headers['Authorization'] = auth
            try:
                with closing(connect_chunk(target, timeout)) as conn:
                    conn.request('POST', target.base_path + '/api/upload?' + urlencode(query),
                                 body=data, headers=headers)
                    result = decode_response(conn.getresponse())
            except (OSError, http.client.HTTPException) as error:
                if not final:
                    raise UploadError(f'upload interrupted at offset {offset}; not resending: {error}') from error
                confirm_final_chunk(target, upload_id, destination, size, auth, timeout)
                print_progress(target, size, size, force=True)
                return size
            received_id = result.get('upload_id')
            if (result.get('ok') is not True or type(received_id) is not int or received_id <= 0 or
                    (upload_id is not None and received_id != upload_id) or
                    type(result.get('written')) is not int or result['written'] != end or
                    result.get('complete') is not final):
                raise UploadError(f'upload confirmation mismatch: {result}')
            upload_id, offset = received_id, end
            chunk_size = result.get('chunk_bytes', CHUNK_SIZE)
            if type(chunk_size) is not int or not 1 <= chunk_size <= MAX_CHUNK_SIZE:
                raise UploadError('invalid upload chunk size from device')
            if size:
                print_progress(target, offset, size, force=final)
            if final:
                return size


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('host', help='host or HTTP(S) URL')
    parser.add_argument('file', type=Path)
    parser.add_argument('--path', required=True, help='absolute destination path on SD')
    parser.add_argument('--overwrite', action='store_true', help='replace an existing file after upload completes')
    parser.add_argument('-u', '--user', default=os.environ.get('AIRBRIDGE_HTTP_USER', 'admin'))
    parser.add_argument('-p', '--password', default=os.environ.get('AIRBRIDGE_HTTP_PASSWORD', 'airbridge'))
    parser.add_argument('--no-auth', action='store_true')
    parser.add_argument('--timeout', type=float, default=60, help='seconds per chunk response (default: 60)')
    args = parser.parse_args(argv)
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    try:
        size = upload(parse_target(args.host), args.file, args.path, args.overwrite,
                      None if args.no_auth else auth_header(args.user, args.password), args.timeout)
        emit(None, f'Uploaded {size} bytes to {args.path}')
        return 0
    except (UploadError, OSError) as error:
        emit(None, f'ERROR: {error}', error=True)
        return 1
    finally:
        finish_status()


if __name__ == '__main__':
    sys.exit(main())
