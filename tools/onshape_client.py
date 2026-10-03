"""A small Onshape REST client: HMAC-signed API-key requests, standard library only.

Keys come from the environment and are never written anywhere:

    export ONSHAPE_ACCESS_KEY=...   ONSHAPE_SECRET_KEY=...
    # optional, for an enterprise stack:  ONSHAPE_API=https://yourco.onshape.com

Create them at https://dev-portal.onshape.com. Document-read scope is enough
for --mates-only; the full geometry path starts an export and may also need
document-write scope.

The signing scheme and the endpoints used here follow Onshape's published API and
the MIT-licensed onshape-to-robot project (Rhoban), which reads the same assembly,
feature and mass-property data. Responses are cached on disk by request. An
unchanged workspace still needs one discovery call to check its microversion;
an immutable version or microversion with a verified local snapshot needs none.
Fetched data can also be re-processed offline.
"""
import base64
import datetime
import hashlib
import hmac
import json
import os
import random
import string
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

DEFAULT_STACK = 'https://cad.onshape.com'


class OnshapeError(RuntimeError):
    pass


def _origin(url):
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme != 'https' or not parsed.hostname or parsed.username or parsed.password or parsed.port:
        raise OnshapeError('Onshape links and API stacks must use HTTPS with a plain host name')
    return f'https://{parsed.hostname.lower()}'


def parse_document_url(url):
    """https://cad.onshape.com/documents/<did>/<w|v|m>/<id>/e/<eid> -> dict.

    Returns the base stack too, so a document on an enterprise stack is fetched from
    there rather than from the public one.
    """
    parsed = urllib.parse.urlparse(url.strip())
    stack = _origin(url.strip())
    configured = os.environ.get('ONSHAPE_API')
    allowed = {DEFAULT_STACK}
    if configured:
        allowed.add(_origin(configured))
    if stack not in allowed:
        raise OnshapeError(f'{stack} is not the configured Onshape host; set ONSHAPE_API={stack} '
                           'for an enterprise account before using its document links')
    parts = [p for p in parsed.path.split('/') if p]
    try:
        d = parts.index('documents')
        did, wvm, wvmid = parts[d + 1], parts[d + 2], parts[d + 3]
        e = parts.index('e')
        eid = parts[e + 1]
    except (ValueError, IndexError):
        raise OnshapeError('not an Onshape document link; open the robot assembly tab in Onshape '
                           'and copy the address bar, which looks like '
                           'https://cad.onshape.com/documents/<id>/w/<id>/e/<id>')
    if wvm not in ('w', 'v', 'm'):
        raise OnshapeError(f'unexpected workspace marker "{wvm}" in the link; expected w, v or m')
    for label, value in (('document', did), ('workspace/version', wvmid), ('element', eid)):
        if len(value) != 24 or any(c not in string.hexdigits for c in value):
            raise OnshapeError(f'the {label} id "{value}" in the link is not a 24-character Onshape id')
    return {'did': did, 'wvm': wvm, 'wvmid': wvmid, 'eid': eid, 'stack': stack}


def sign(method, path, query, date, nonce, content_type, access_key, secret_key):
    """The Authorization header value for one request."""
    text = '\n'.join([method, nonce, date, content_type, path, query, '']).lower().encode('utf-8')
    signature = base64.b64encode(hmac.new(secret_key.encode('utf-8'), text, hashlib.sha256).digest())
    return f'On {access_key}:HmacSHA256:{signature.decode("utf-8")}'


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class BudgetExceeded(OnshapeError):
    pass


class Client:
    """Every call that reaches Onshape is counted, because a free or student account
    has 2,500 a year. Responses are cached on disk: pass `version` (the document's
    microversion) so a cached answer is reused only while the CAD is unchanged."""

    def __init__(self, stack=None, cache_dir=None, access_key=None, secret_key=None, log=print, budget=None):
        self.stack = _origin(stack or os.environ.get('ONSHAPE_API') or DEFAULT_STACK)
        self.access_key = access_key or os.environ.get('ONSHAPE_ACCESS_KEY')
        self.secret_key = secret_key or os.environ.get('ONSHAPE_SECRET_KEY')
        self.cache_dir = Path(cache_dir) if cache_dir else None
        self.log = log
        self.calls = 0
        self.budget = budget
        self._opener = urllib.request.build_opener(_NoRedirect)

    def _require_keys(self):
        if not self.access_key or not self.secret_key:
            raise OnshapeError('ONSHAPE_ACCESS_KEY and ONSHAPE_SECRET_KEY are not set. Create an API key '
                               'at https://dev-portal.onshape.com and export both in your shell; they '
                               'are read from the environment and never stored')

    def _cache_path(self, key):
        if not self.cache_dir:
            return None
        return self.cache_dir / hashlib.sha256(key.encode('utf-8')).hexdigest()[:32]

    def request(self, method, path, query=None, body=None, binary=False, accept='application/json',
                version=None, fresh=False):
        """One API call. `version` salts the cache key; `fresh` skips the cache read."""
        query_text = urllib.parse.urlencode(sorted((query or {}).items()))
        payload = json.dumps(body).encode('utf-8') if body is not None else None
        key = '|'.join([self.stack, self.access_key or '', method, path, query_text,
                        (payload or b'').decode('utf-8'), accept, str(binary), version or ''])
        cached = None if method != 'GET' and version is None else self._cache_path(key)
        if cached and cached.exists() and not fresh:
            data = cached.read_bytes()
            return data if binary else json.loads(data.decode('utf-8'))
        self._require_keys()
        url = self.stack + path + ('?' + query_text if query_text else '')
        for _ in range(5):   # Onshape answers some downloads with a redirect to another host.
            parsed = urllib.parse.urlparse(url)
            origin = _origin(url)
            signed = origin == self.stack
            if not signed and method != 'GET':
                raise OnshapeError('Onshape redirected a write request outside its API host; refusing to send it')
            if signed and self.budget is not None and self.calls >= self.budget:
                raise BudgetExceeded(f'stopped at the call budget of {self.budget}; nothing past it was sent. '
                                     'Raise --max-calls if you mean to spend more')
            date = datetime.datetime.utcnow().strftime('%a, %d %b %Y %H:%M:%S GMT')
            nonce = ''.join(random.choice(string.ascii_letters + string.digits) for _ in range(25))
            content_type = 'application/json'
            headers = {'Date': date, 'On-Nonce': nonce, 'Content-Type': content_type, 'Accept': accept,
                       'User-Agent': 'vex-sim onshape import'}
            if signed:
                headers['Authorization'] = sign(method, parsed.path, parsed.query, date, nonce, content_type,
                                                self.access_key, self.secret_key)
            request = urllib.request.Request(url, data=payload, headers=headers, method=method)
            self.calls += int(signed)
            try:
                with self._opener.open(request, timeout=180) as response:
                    data = response.read()
                break
            except urllib.error.HTTPError as error:
                if error.code in (301, 302, 303, 307, 308) and error.headers.get('Location'):
                    url = urllib.parse.urljoin(url, error.headers['Location'])
                    continue
                if signed and 400 <= error.code < 600:
                    self.calls -= 1   # Onshape does not bill a refused call; neither does this count.
                text = error.read().decode('utf-8', 'replace')[:400]
                hint = {401: ' -- the API keys were rejected; check both are copied exactly',
                        402: ' -- this account has used its yearly API calls; they reset on the plan '
                             'anniversary, or Onshape sells more',
                        403: ' -- these keys cannot read this document; the owner has to share it '
                             'with your Onshape account, or make it public',
                        404: ' -- no such document, workspace or tab; check the link',
                        429: ' -- Onshape rate limit reached; wait a minute and run again, cached '
                             'responses will not be re-fetched'}.get(error.code, '')
                raise OnshapeError(f'Onshape answered {error.code} for {path}{hint}\n{text}')
            except urllib.error.URLError as error:
                raise OnshapeError(f'could not reach {self.stack}: {error.reason}')
        else:
            raise OnshapeError(f'too many redirects fetching {path}')
        if cached:
            cached.parent.mkdir(parents=True, exist_ok=True)
            cached.write_bytes(data)
        return data if binary else json.loads(data.decode('utf-8'))

    def get(self, path, query=None, binary=False, accept='application/json', version=None, fresh=False):
        return self.request('GET', path, query, None, binary, accept, version, fresh)

    # --- the handful of endpoints an import needs -------------------------------
    def assembly(self, did, wvm, wvmid, eid, configuration='default', fresh=True):
        """Always asked fresh by default: its microversion is how everything else knows
        whether the CAD has changed since the last fetch."""
        return self.get(f'/api/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}',
                        {'includeMateFeatures': 'true', 'includeMateConnectors': 'true',
                         'includeNonSolids': 'false', 'configuration': configuration}, fresh=fresh)

    def assembly_features(self, did, wvm, wvmid, eid, configuration='default', link=None, version=None):
        query = {'configuration': configuration}
        if link:
            query['linkDocumentId'] = link
        return self.get(f'/api/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}/features', query, version=version)

    def mate_values(self, did, wvm, wvmid, eid, configuration='default', version=None):
        return self.get(f'/api/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}/matevalues',
                        {'configuration': configuration}, version=version)

    def variables(self, did, wvm, wvmid, eid, configuration='default', version=None):
        return self.get(f'/api/variables/d/{did}/{wvm}/{wvmid}/e/{eid}/variables',
                        {'configuration': configuration, 'includeValuesAndReferencedVariables': 'true'},
                        version=version)

    def assembly_mass(self, did, wvm, wvmid, eid, configuration='default', version=None):
        return self.get(f'/api/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}/massproperties',
                        {'configuration': configuration}, version=version)

    def export_gltf(self, did, wvm, wvmid, eid, configuration='default', version=None):
        """Start a whole-assembly glTF export: every part's mesh and colour in one file."""
        return self.request('POST', f'/api/assemblies/d/{did}/{wvm}/{wvmid}/e/{eid}/export/gltf',
                            {'configuration': configuration},
                            {'storeInDocument': False,
                             'meshParams': {'resolution': 'COARSE', 'unit': 'METER'}})

    def translation(self, translation_id):
        return self.get(f'/api/translations/{translation_id}', fresh=True)

    def external_data(self, did, fid, version=None):
        return self.get(f'/api/documents/d/{did}/externaldata/{fid}', binary=True, accept='*/*', version=version)

    def part_stl(self, instance, link):
        """One part's mesh. Asked for at 0.8 mm chordal tolerance: a VEX robot is thousands
        of parts full of holes, and Onshape's default fineness puts it past what the
        simulator renders at speed. If a stack refuses the tolerance, take its default."""
        wvm, wvmid = _instance_version(instance)
        path = (f'/api/parts/d/{instance["documentId"]}/{wvm}/{wvmid}/e/{instance["elementId"]}'
                f'/partid/{urllib.parse.quote(instance["partId"], safe="")}/stl')
        query = {'mode': 'binary', 'units': 'meter', 'grouping': 'true',
                 'configuration': instance.get('configuration') or 'default', 'linkDocumentId': link}
        try:
            return self.get(path, dict(query, chordTolerance='0.0008'), binary=True, accept='*/*')
        except OnshapeError as error:
            if ' 400 ' not in str(error):
                raise
            return self.get(path, query, binary=True, accept='*/*')


def _instance_version(instance):
    if instance.get('documentVersion'):
        return 'v', instance['documentVersion']
    return 'm', instance['documentMicroversion']
