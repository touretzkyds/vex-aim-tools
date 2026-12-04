"""Session-local PDF retrieval for OpenRouter conversations."""

from io import BytesIO
from threading import Lock
from typing import NamedTuple

import numpy as np
from pypdf import PdfReader
from pypdf.errors import PdfReadError

from .document_upload import DocumentError


class Passage(NamedTuple):
    filename: str
    page: int
    text: str


class PDFIndex:
    EMBEDDING_MODEL = 'baai/bge-m3'
    CHUNK_SIZE = 1200
    CHUNK_OVERLAP = 200
    BATCH_SIZE = 32

    def __init__(self, client, record_cost):
        self.client = client
        self.record_cost = record_cost
        self.documents = {}
        self.lock = Lock()

    def _embed(self, texts):
        result = self.client.embeddings.create(model=self.EMBEDDING_MODEL,
                                               input=texts, encoding_format='float')
        self.record_cost(result)
        rows = sorted(result.data, key=lambda row: row.index)
        vectors = np.array([row.embedding for row in rows], dtype=np.float32)
        return vectors / np.linalg.norm(vectors, axis=1, keepdims=True)

    def add_pdf(self, filename, data):
        passages = []
        try:
            reader = PdfReader(BytesIO(data))
            for number, page in enumerate(reader.pages, 1):
                text = ' '.join((page.extract_text() or '').split())
                for start in range(0, len(text), self.CHUNK_SIZE - self.CHUNK_OVERLAP):
                    end = start + self.CHUNK_SIZE
                    passages.append(Passage(filename, number, text[start:end]))
                    if end >= len(text):
                        break
        except PdfReadError as exc:
            raise DocumentError('Could not read this PDF.') from exc

        if not passages:
            raise DocumentError('This PDF has no selectable text. Use a text PDF or an OCR copy.')

        batches = [self._embed([p.text for p in passages[i:i + self.BATCH_SIZE]])
                   for i in range(0, len(passages), self.BATCH_SIZE)]
        vectors = np.concatenate(batches)
        with self.lock:
            self.documents[filename] = (passages, vectors)

    def search(self, text, limit):
        with self.lock:
            documents = list(self.documents.values())
        if not documents:
            return []

        query = self._embed([text])[0]
        ranked = [(score, passage) for passages, vectors in documents
                  for score, passage in zip(vectors @ query, passages)]
        ranked.sort(key=lambda item: item[0], reverse=True)
        return [passage._asdict() for _, passage in ranked[:limit]]
