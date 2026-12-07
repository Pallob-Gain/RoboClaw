const net = require('net');
const { ReadlineParser }=require('@serialport/parser-readline');
const serialSystem=require('./serialSystem.js');

module.exports=class tcpSerialDevice extends serialSystem{
    ip;
    port;
    client;

    setIpAddress(ip,port){
        this.ip=Array.isArray(ip)?ip.join('.'):ip;
        this.port=port;
    }

    constructor(ip,port,options={}){
        if(!('delimiter' in options))options.delimiter=null;
        if(!('timeout' in options))options.timeout=3000;
        if(!('keepAliveDelay' in options))options.keepAliveDelay=1000;

        super();

        this.setIpAddress(ip,port);

        this.onOpen(() => {

            return new Promise(async (accept, reject) => {
                try{

                    await this.closeSocket();

                    const socket = new net.Socket();
                    this.client = socket;

                    //packets are a few bytes and every one waits for a reply: send them immediately
                    socket.setNoDelay(true);
                    //notice a serial bridge that lost power or network, which would otherwise never close the socket
                    socket.setKeepAlive(true,options.keepAliveDelay);

                    //events from a socket that has since been replaced must not touch the current connection
                    const isCurrent=()=>this.client===socket;

                    let client_open_monitor=setTimeout(async ()=>{
                        if(isCurrent())await this.closeSocket();
                        else socket.destroy();
                        reject('TCP  Connect Timeout');
                    },options.timeout);

                    // Connect to the server
                    socket.connect(this.port, this.ip, () => {
                        clearTimeout(client_open_monitor);
                        accept(socket);
                    });

                    if(options.delimiter){
                        this.lineParser = socket.pipe(new ReadlineParser({ delimiter:options.delimiter }));
                        this.lineParser.on('data', (line) =>{
                            if(isCurrent())this.dataUpdate(line);
                        });
                    }
                    else{
                        // Listening for data from the server
                        socket.on('data', (data) => {
                            if(isCurrent())this.dataUpdate(data);
                        });
                    }

                    // Handle connection close
                    socket.on('close', () => {
                        if(isCurrent())this.close();
                    });

                    socket.on('error', (err) => {
                        clearTimeout(client_open_monitor);
                        reject(err);
                        if(isCurrent())this.error(err);
                    });

                }
                catch(err){
                    reject(err);
                }
            });
        });

        this.onWrite((data, cb) => {
            if(!this.client)return cb(new Error('TCP client is not available.'));
            try{
                //the callback fires once the data is handed to the OS, or with an error if the socket failed
                this.client.write(data,(err)=>cb(err||null));
            }
            catch(err){
                cb(err);
            }
        });


        this.onClose(async  () => {
            await this.closeSocket();
        }); //close serial

    }

    async closeSocket(){
        const socket=this.client;
        this.client=null;
        if(socket)socket.destroy();
    }

}
