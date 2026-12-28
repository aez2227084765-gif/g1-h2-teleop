const vm=require('vm'),fs=require('fs'),assert=require('assert');
const src=fs.readFileSync(__dirname+'/../04_离线验证/Revo2键盘预览.html','utf8').split('<script>')[1].split('</script>')[0];
let el={},handler;
vm.runInNewContext(src+`
assert.equal(document.querySelector('main').innerHTML.match(/<output>/g).length,12);
step('s');assert.equal(values[0][2],74);assert.equal(values[1][2],49);
step('k');assert.equal(values[1][2],24);
step('escape');step('s');assert.equal(values[0][2],74);
step('enter');step('r');assert.deepEqual(values,base);
step('0');for(let i=0;i<50;i++){step('a');step('l')}
assert(values[0].every(x=>x===0)&&values[1].every(x=>x===1000));step('r');
`,{document:{querySelector:()=>el,addEventListener:(_,f)=>handler=f},assert});
handler({key:'s',preventDefault(){},repeat:true});assert(!el.innerHTML.includes('>74<'));
console.log('12 channels, isolation, lock, reset, bounds, repeat OK')
