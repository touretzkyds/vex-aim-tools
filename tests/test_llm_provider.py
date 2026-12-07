"""Exercise the listener settings and both providers without keys or hardware."""

import asyncio
from io import BytesIO
import os
from threading import Event
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import openai
from pypdf import PdfWriter
from pypdf.generic import DecodedStreamObject, DictionaryObject, NameObject

from aim_fsm import speech_rec
from aim_fsm.openai_client import OpenAIClient

URL = 'http://127.0.0.1:51327'


def fixture_pdf():
    writer = PdfWriter()
    page = writer.add_blank_page(width=300, height=300)
    font = writer._add_object(DictionaryObject({
        NameObject('/Type'): NameObject('/Font'),
        NameObject('/Subtype'): NameObject('/Type1'),
        NameObject('/BaseFont'): NameObject('/Helvetica'),
    }))
    page[NameObject('/Resources')] = DictionaryObject({
        NameObject('/Font'): DictionaryObject({NameObject('/F1'): font}),
    })
    stream = DecodedStreamObject()
    stream.set_data(b'BT /F1 12 Tf 20 260 Td (The fixture answer is cobalt.) Tj ET')
    page[NameObject('/Contents')] = writer._add_object(stream)
    output = BytesIO()
    writer.write(output)
    return output.getvalue()


class ProviderTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        env = patch.dict(os.environ, {'OPENROUTER_API_KEY': 'router-test',
                                      'OPENAI_API_KEY': 'direct-test'}, clear=True)
        env.start()
        self.addCleanup(env.stop)
        key = patch.object(openai, 'api_key', None)
        key.start()
        self.addCleanup(key.stop)
        self.direct = Mock()
        self.router = Mock()
        providers = {'https://openrouter.ai/api/v1': self.router,
                     'https://api.openai.com/v1': self.direct}
        sdk = patch.object(openai, 'OpenAI', side_effect=lambda *, base_url, **kw: providers[base_url])
        sdk.start()
        self.addCleanup(sdk.stop)
        self.router.responses.create.return_value = NS(output_text='Router reply', usage=NS(cost=.02))
        self.router.embeddings.create.side_effect = lambda *, input, **kw: NS(
            data=[NS(index=i, embedding=[1., 0.]) for i, _ in enumerate(input)],
            usage=NS(cost=.01))
        self.direct.responses.create.return_value = NS(output_text='Direct reply')
        self.direct.vector_stores.create.return_value = NS(id='direct-pdf')
        self.direct.vector_stores.files.upload_and_poll.return_value = NS(status='completed')

    async def init_robot(self, **kwargs):
        self.replies = asyncio.Queue()
        robot = NS(loop=asyncio.get_running_loop(),
                   world_map=NS(get_prompt=lambda: 'world context'),
                   erouter=NS(post=lambda event: self.replies.put_nowait(event.response)))
        self.client = robot.openai_client = OpenAIClient(robot, **kwargs)
        state = patch.object(speech_rec, 'robot', robot, create=True)
        state.start()
        self.addCleanup(state.stop)

    async def request(self, path, *, method='get', **kwargs):
        web = speech_rec.app.test_client()
        return await asyncio.to_thread(getattr(web, method), path, base_url=URL, **kwargs)

    async def choose(self, provider):
        return await self.request('/api/llm-provider', method='post', json={'provider': provider})

    async def reply(self, prompt):
        self.client.query(prompt)
        return await asyncio.wait_for(self.replies.get(), timeout=2)

    async def upload(self):
        reply = await self.request('/api/upload-script', method='post',
                                   data={'file': (BytesIO(fixture_pdf()), 'fixture.pdf')})
        self.assertEqual(reply.status_code, 200, reply.get_json())

    async def test_switching_routes_chat_and_pdfs_without_sharing_context(self):
        await self.init_robot()
        page = await self.request('/')
        self.assertIn(b'<select id="llmProvider"', page.data)
        page.close()
        self.assertEqual((await self.request('/api/llm-provider')).json['provider'], 'openrouter')
        self.assertIsNone(self.client.client)
        self.assertEqual((await self.request('/api/llm-model', method='post',
                           json={'model': 'anthropic/example'})).status_code, 200)
        await self.upload()
        self.assertEqual(await self.reply('What is the fixture answer?'), 'Router reply')
        args = self.router.responses.create.call_args.kwargs
        self.assertEqual(args['model'], 'anthropic/example')
        self.assertIn('cobalt', str(args['input']))
        self.assertNotIn('tools', args)
        self.assertTrue((await self.request('/api/session-spend')).json['enabled'])
        self.assertEqual(self.direct.mock_calls, [])

        self.assertEqual((await self.choose('openai')).status_code, 200)
        self.assertIs(self.client.client, self.direct)
        self.assertEqual(self.client.documents, [])
        self.assertEqual(await self.reply('Fresh direct turn'), 'Direct reply')
        direct = self.direct.responses.create.call_args.kwargs
        self.assertEqual(direct['model'], 'gpt-5.5')
        self.assertNotIn('fixture.pdf', str(direct))
        self.assertEqual(direct['tools'], [])
        self.assertFalse((await self.request('/api/session-spend')).json['enabled'])
        await self.upload()
        self.assertEqual(await self.reply('Search the direct PDF'), 'Direct reply')
        self.assertEqual(self.direct.responses.create.call_args.kwargs['tools'][0]['vector_store_ids'],
                         ['direct-pdf'])
        self.assertEqual(self.router.responses.create.call_count, 1)

        self.assertEqual((await self.choose('openrouter')).status_code, 200)
        self.assertIsNone(self.client.client)
        self.assertEqual(await self.reply('Fresh routed turn'), 'Router reply')
        args = self.router.responses.create.call_args.kwargs
        self.assertNotIn('Search the direct PDF', str(args))
        self.assertNotIn('fixture.pdf', str(args))
        self.assertEqual(args['model'], 'anthropic/example')

    async def test_model_change_applies_to_next_reply_and_refresh(self):
        await self.init_robot()
        await self.upload()
        await self.reply('What is the fixture answer?')
        response = await self.request('/api/llm-model', method='post',
                                      json={'model': 'meta-llama/example'})
        self.assertEqual(response.status_code, 200)
        self.assertEqual((await self.request('/api/llm-provider')).json['model'],
                         'meta-llama/example')
        self.assertEqual(await self.reply('What is the fixture answer?'), 'Router reply')
        args = self.router.responses.create.call_args.kwargs
        self.assertEqual(args['model'], 'meta-llama/example')
        self.assertIn('cobalt', str(args['input']))

    async def test_direct_model_picker_keeps_provider_choices_separate(self):
        await self.init_robot()
        router_model = self.client.router_model
        self.assertEqual((await self.choose('openai')).status_code, 200)
        result = await self.request('/api/llm-model', method='post',
                                    json={'model': 'gpt-test', 'provider': 'openai'})
        self.assertEqual(result.status_code, 200)
        self.assertEqual(await self.reply('Hello'), 'Direct reply')
        self.assertEqual(self.direct.responses.create.call_args.kwargs['model'], 'gpt-test')
        self.assertEqual((await self.choose('openrouter')).json['model'], router_model)
        self.assertEqual((await self.choose('openai')).json['model'], 'gpt-test')

    async def test_key_and_moderation_errors_do_not_fall_back(self):
        os.environ.pop('OPENROUTER_API_KEY')
        await self.init_robot()
        self.assertIn('OPENROUTER_API_KEY', await self.reply('Hello'))
        self.assertEqual((await self.choose('unexpected')).status_code, 400)
        self.assertEqual(self.direct.mock_calls, [])
        self.assertEqual((await self.choose('openai')).status_code, 200)
        self.assertEqual(await self.reply('Hello'), 'Direct reply')

    async def test_router_only_and_moderation_guard(self):
        os.environ.pop('OPENAI_API_KEY')
        await self.init_robot()
        self.assertEqual(await self.reply('Hello'), 'Router reply')
        self.client.oneshot_query('What can you see?', np.zeros((8, 8, 3), dtype=np.uint8))
        self.assertEqual(await asyncio.wait_for(self.replies.get(), 2), 'Router reply')
        parts = self.router.responses.create.call_args.kwargs['input'][0]['content']
        self.assertTrue(parts[1]['image_url'].startswith('data:image/jpeg;base64,'))
        response = await self.choose('openai')
        self.assertIn('OPENAI_API_KEY', response.json['error'])
        self.assertEqual(self.client.provider, 'openrouter')
        self.client.use_moderation = True
        self.assertIn('moderation', await self.reply('Hello'))
        self.assertEqual(self.router.responses.create.call_count, 2)
        self.assertEqual(self.direct.mock_calls, [])

    async def test_spend_breakdown_counts_replayed_images_without_double_counting(self):
        await self.init_robot()
        self.router.responses.create.return_value = NS(
            output_text='Router reply', usage=NS(cost=.02, input_tokens=100, output_tokens=2))
        self.client.robot.camera_image = np.zeros((8, 8, 3), dtype=np.uint8)
        self.client.camera_query('What do you see?')
        self.assertEqual(await asyncio.wait_for(self.replies.get(), 2), 'Router reply')
        self.assertEqual(await self.reply('#autonomous'), 'Router reply')
        self.client._record_openrouter_cost(NS(usage=NS(cost=.01, prompt_tokens=10)))
        self.router.responses.create.return_value = NS(output_text='Router reply', usage=None)
        self.assertEqual(await self.reply('Hi'), 'Router reply')
        result = (await self.request('/api/session-spend')).json
        rows = result['breakdown']
        self.assertTrue(result['incomplete'])
        self.assertAlmostEqual(result['usd'], .05)
        self.assertEqual(rows['interactive']['requests'], 2)
        self.assertEqual(rows['idle']['requests'], 1)
        self.assertEqual(rows['embeddings']['input_tokens'], 10)
        self.assertEqual(rows['image_requests']['images'], 3)
        self.assertEqual(rows['image_requests']['input_tokens'], 200)
        self.assertEqual(rows['image_requests']['output_tokens'], 4)
        self.assertAlmostEqual(rows['image_requests']['usd'], .04)

    async def test_switch_discards_in_flight_replies(self):
        await self.init_robot()
        entered, release, finished = Event(), Event(), Event()

        def slow_reply(**kwargs):
            entered.set()
            release.wait(timeout=4)
            finished.set()
            return NS(output_text='Old reply', usage=NS(cost=.02))

        self.router.responses.create.side_effect = slow_reply
        task = self.client.robot.loop.create_task(self.client.openai_oneshot_query('Old request'))
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 2))
            self.assertEqual((await self.choose('openai')).status_code, 200)
        finally:
            release.set()
        await asyncio.wait_for(task, 2)
        self.assertTrue(finished.is_set())
        self.assertTrue(self.replies.empty())
        self.assertEqual(await self.reply('New request'), 'Direct reply')

    async def test_switch_waits_for_pdf_upload(self):
        await self.init_robot()
        original = self.router.embeddings.create.side_effect
        entered, release = Event(), Event()

        def slow_embeddings(**kwargs):
            entered.set()
            release.wait(timeout=4)
            return original(**kwargs)

        self.router.embeddings.create.side_effect = slow_embeddings
        upload = asyncio.create_task(self.upload())
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 2))
            response = await self.choose('openai')
            self.assertIn('Wait for the PDF', response.json['error'])
            self.assertEqual(self.client.provider, 'openrouter')
        finally:
            release.set()
        await asyncio.wait_for(upload, 2)
        self.assertEqual((await self.choose('openai')).status_code, 200)
        self.assertEqual(self.client.documents, [])
