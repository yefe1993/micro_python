
"""
统一日志模块：按 info、debug、warn、error 分级，便于量产时一键关闭不必要的打印。

用法：
  from utils.logger import log_info, log_debug, log_warn, log_error, LOG_LEVEL, WARN

  log_debug("调试信息")           # 仅当 LOG_LEVEL=DEBUG(0) 时输出
  log_info("正常流程信息")        # LOG_LEVEL 为 DEBUG/INFO 时输出
  log_warn("警告，可恢复")        # LOG_LEVEL 为 DEBUG/INFO/WARN 时输出
  log_error("错误", e)            # 始终输出（除非 LOG_LEVEL=NONE）

量产时一键关闭不必要的打印：
  在本文件顶部将 LOG_LEVEL 改为 WARN、ERROR 或 NONE：
  - WARN(2)：仅输出警告和错误
  - ERROR(3)：仅输出错误
  - NONE(4)：关闭所有日志
"""


DEBUG = 0
INFO = 1
WARN = 2
ERROR = 3
NONE = 4  



LOG_LEVEL = INFO


def _log(level, prefix, *args):
    if level >= LOG_LEVEL:
        print(prefix, *args)


def log_debug(*args):
    _log(DEBUG, "[DEBUG]", *args)


def log_info(*args):
    _log(INFO, "[INFO]", *args)


def log_warn(*args):
    _log(WARN, "[WARN]", *args)


def log_error(*args):
    _log(ERROR, "[ERROR]", *args)


