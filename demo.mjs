import {frame,sweep} from './src/geometry.mjs';
const {vertices,...geometry}=frame();
console.log(JSON.stringify({model:"2D prescribed geometry; not dynamics",geometry,sweep:sweep()},null,2));
