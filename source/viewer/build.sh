# needs: npm i three@0.170 esbuild in /tmp/web
cd "$(dirname "$0")" && python3 pack.py && NODE_PATH=/tmp/web/node_modules /tmp/web/node_modules/.bin/esbuild main.js --bundle --minify --format=iife --loader:.b64=text --outfile=/tmp/web/app2.js --log-level=error && python3 -c "
h=open('index.html').read(); j=open('/tmp/web/app2.js').read().replace('</script','<\\\\/script'); o=h.replace('/*APP*/',j); open('/home/user/humanoid_v3/Humanoid_V3_viewer.html','w').write(o); print(len(o)/1e6,'MB html')"
