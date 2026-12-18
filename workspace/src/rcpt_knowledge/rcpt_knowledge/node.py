import rclpy
from rclpy.node import Node

from rcpt_common.floor_map import load_floor_map
from rcpt_conversation.client import ChatClient, load_api_key
from rcpt_msgs.srv import Ask

from . import invent


class KnowledgeNode(Node):
    """knowledge/ask for the conversation's search_knowledge tool. The RAG chatbot (Extension 1) is not built yet:
    backend `none` finds nothing; `invent` has a cloud LLM make the passages up (invent.py; demos only)."""

    def __init__(self):
        super().__init__('knowledge')
        self.declare_parameter('map_file', '')
        self.declare_parameter('backend', 'none')
        self.declare_parameter('base_url', 'https://api.openai.com/v1')
        self.declare_parameter('model', 'gpt-6-luna')
        self.declare_parameter('api_key_env', 'CONVERSATION_API_KEY')
        self.declare_parameter('api_key_file', '')
        self.declare_parameter('timeout_s', 10.0)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self._backend = p('backend')
        self._client = None
        if self._backend == 'invent':
            fm = load_floor_map(p('map_file'))
            self._system = invent.system_prompt({pid: fm.names.get(pid, {}) for pid in fm.places})
            self._client = ChatClient(p('base_url'), load_api_key(p('api_key_env'), p('api_key_file')), p('model'),
                                      {'max_completion_tokens': 400, 'reasoning_effort': 'none'})
            self.get_logger().warn('knowledge backend INVENT: answers are made up by an LLM (demo only)')
        self.create_service(Ask, 'knowledge/ask', self._on_ask)
        self.get_logger().info(f'knowledge ready (backend={self._backend})')

    def _on_ask(self, req, res):
        if self._client is None:
            res.success, res.answer, res.error = False, '', 'knowledge base not configured'
            return res
        body = {'messages': [{'role': 'system', 'content': self._system},
                             {'role': 'user', 'content': invent.user_prompt(req.question, req.language)}]}
        try:
            text = invent.passages(self._client.complete(body, self.get_parameter('timeout_s').value)['content'] or '')
        except Exception as exc:   # network, timeout, HTTP error
            self.get_logger().error(f'invent failed: {exc}')
            text = ''
        res.success, res.answer, res.error = bool(text), text, '' if text else 'no answer'
        if text:
            self.get_logger().info(f'invented for {req.question!r}:\n{text}')
        return res


def main(args=None):
    rclpy.init(args=args)
    node = KnowledgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
