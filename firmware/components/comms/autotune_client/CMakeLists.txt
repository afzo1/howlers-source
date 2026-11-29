# Cliente del servidor de autotuning (P5b): el protocolo TCP de
# bench_pid_autotuning (telemetry.c) hacia python_server.py. Ver
# include/autotune_client.h.
idf_component_register(
    SRCS "autotune_proto.c" "autotune_socket.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES lwip
)
