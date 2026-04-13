import usys
import _thread
from usr.utils.logger import log_error


class EventStore:
    """
    事件总线核心存储类
    管理事件订阅关系和分发逻辑
    """

    def __init__(self):
        self.map = {}  
        self.log = None
        self.filters = []  

    def add_filter(self, flt):
        """
        添加事件过滤器
        """
        self.filters.append(flt)

    def subscribe(self, event, cb):
        """
        订阅事件 (支持多订阅)
        :param event: 事件名称（字符串）
        :param cb: 回调函数，需接受 (topic, msg) 两个参数
        """
        if event not in self.map:
            self.map[event] = []

        
        if cb not in self.map[event]:
            self.map[event].append(cb)

    def unsubscribe(self, event, cb=None):
        """
        取消订阅
        :param event: 事件名称
        :param cb: 指定取消的回调函数，如果为 None 则取消该事件的所有订阅
        """
        if event in self.map:
            if cb:
                if cb in self.map[event]:
                    self.map[event].remove(cb)
            else:
                self.map.pop(event)

    def publish_sync(self, event, msg=None):
        """
        同步发布事件
        直接在当前线程执行回调函数，并返回执行结果
        注意：如果有多个订阅者，将返回最后一个非 None 的返回值
        :return: 回调函数的返回值
        """
        res = None
        if event in self.map:
            cbs = self.map[event]
            for cb in cbs:
                try:
                    r = cb(event, msg)
                    if r is not None:
                        res = r
                except Exception as e:
                    
                    log_error("[EventMesh] Error in event '{}':".format(event))
                    usys.print_exception(e)
        return res

    def _async_runner(self, cbs, event, msg):
        """
        异步执行辅助函数
        """
        for cb in cbs:
            try:
                cb(event, msg)
            except Exception as e:
                log_error("[EventMesh] Async error in '{}':".format(event))
                usys.print_exception(e)

    def publish_async(self, event, msg=None):
        """
        异步发布事件
        启动新线程执行回调函数
        """
        if event in self.map:
            cbs = self.map[event]
            if cbs:
                
                _thread.start_new_thread(self._async_runner, (cbs[:], event, msg))



_event_store = EventStore()


def subscribe(event, cb):
    """
    全局订阅接口
    """
    _event_store.subscribe(event, cb)


def unsubscribe(event):
    """
    全局取消订阅接口
    """
    _event_store.unsubscribe(event)


def publish_sync(event, msg=None):
    """
    全局同步发布接口
    """
    return _event_store.publish_sync(event, msg)


def publish_async(event, msg=None):
    """
    全局异步发布接口
    """
    return _event_store.publish_async(event, msg)
