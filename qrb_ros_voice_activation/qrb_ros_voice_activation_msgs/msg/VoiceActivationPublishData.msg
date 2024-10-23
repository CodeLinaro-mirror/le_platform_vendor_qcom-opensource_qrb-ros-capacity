# client's cookie
uint32 cookie
# voice activation handle, value is valid if greater than 0
uint32 event_id
# capture buffer which includes keyword samples capture data, if client need
uint32 sample_rate
uint32 channels
uint32 capture_buffer_size
uint8[] capture_buffer
