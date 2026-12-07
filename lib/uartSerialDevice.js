var { SerialPort }=require('serialport');
const { ReadlineParser }=require('@serialport/parser-readline');
const serialSystem=require('./serialSystem.js');

module.exports=class uartSerialDevice extends serialSystem{
    path;
    buadrate;
    serial;

    configUart(path,buadrate){
        this.path=path;
        this.buadrate=buadrate;
    }

    set(options,callback){
        if(this.serial){
            return new Promise((resolve,reject)=>{
                var timeChecker=setTimeout(()=>{
                    reject('Serial setting timeout');
                },2000);

                this.serial.set(options,()=>{
                    clearTimeout(timeChecker);
                    if(callback)callback();
                    resolve(true);
                });
            });
        }
    }

    getList(){
        return SerialPort.list();
    }

    //close the current port and wait until the OS has released it
    closePort(){
        const port=this.serial;
        this.serial=null;
        if(!port)return Promise.resolve();

        return new Promise((resolve)=>{
            try{
                //close() reports "Port is not open" through the callback when it was never opened
                port.close(()=>resolve());
            }
            catch(err){
                resolve();
            }
        });
    }

    constructor(path,buadrate,options={}){
        if(!('delimiter' in options))options.delimiter=null;
        if(!('timeout' in options))options.timeout=3000;

        super();

        this.configUart(path,buadrate);

        this.onOpen(() => {
            return new Promise(async (accept, reject) => {
                try{
                    //reopening the same path before the old handle is released fails (Access denied on Windows)
                    await this.closePort();

                    let serial_open_monitor=null;

                    const port=new SerialPort({path:this.path,baudRate: this.buadrate}, (err)=>{
                        if(err){
                            clearTimeout(serial_open_monitor);
                            reject(err);
                        }
                    });
                    this.serial=port;

                    //events from a port that has since been replaced must not touch the current connection
                    const isCurrent=()=>this.serial===port;

                    serial_open_monitor=setTimeout(()=>{
                        if(isCurrent())this.closePort();
                        else port.close(()=>{});
                        reject('Serial Connect Timeout');
                    },options.timeout);

                    port.on('open',()=>{
                        clearTimeout(serial_open_monitor);
                        accept(port);
                    });

                    if(options.delimiter){
                        this.lineParser = port.pipe(new ReadlineParser({ delimiter:options.delimiter }));
                        this.lineParser.on('data', (line) =>{
                            if(isCurrent())this.dataUpdate(line);
                        });
                    }
                    else{
                        // Listening for data from the server
                        port.on('data', (data) => {
                            if(isCurrent())this.dataUpdate(data);
                        });
                    }

                    // Handle connection close
                    port.on('close', (...args) => {
                        if(isCurrent())this.close(...args);
                    });

                    port.on('error', (...args) => {
                        reject(...args);
                        if(isCurrent())this.error(...args);
                    });
                }
                catch(err){
                    reject(err);
                }
            });
        });

        this.onWrite((data, cb) => {
            if(!this.serial)return cb(new Error('Serial port is not available.'));

            this.serial.write(data,(err)=>{
                if (err){
                    return cb(err);
                }

                if(!this.serial)return cb(new Error('Serial port closed while writing.'));
                this.serial.drain((err)=> {
                    cb(err);
                });

            });

        });

        this.onClose(() => {
            this.closePort();
        }); //close serial

    }

}

