# Cliente del servidor de autotuning: el protocolo TCP del banco de autotuning
# hacia python_server.py. Ver include/autotune_client.h.
idf_component_register(
    SRCS "autotune_proto.c" "autotune_socket.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES lwip
)
